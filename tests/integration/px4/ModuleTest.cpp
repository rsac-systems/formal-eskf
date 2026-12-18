// SPDX-License-Identifier: BSD-3-Clause
#include "FormalEskf.hpp"
#include "ModuleTest.hpp"
#include <modules/land_detector/MulticopterLandDetector.h>
#include <modules/sensors/vehicle_imu/VehicleIMU.hpp>
#include <lib/geo/geo.h>
#include <modules/commander/HealthAndArmingChecks/checks/estimatorCheck.hpp>
#include <modules/commander/HealthAndArmingChecks/checks/modeCheck.hpp>
#include <modules/commander/HealthAndArmingChecks/checks/offboardCheck.hpp>
#include <modules/commander/ModeUtil/mode_requirements.hpp>
#include <modules/mc_att_control/mc_att_control.hpp>
#include <modules/mc_pos_control/MulticopterPositionControl.hpp>
#include <matrix/matrix/math.hpp>
using formal_eskf::testing::clock_us;
using formal_eskf::testing::dependency_failures;
using formal_eskf::testing::expect;
using formal_eskf::testing::InsSessionTest;

#include <array>
#include <atomic>
#include <thread>
#include <mutex>
#include <new>
#include <cerrno>
#include <bit>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <chrono>
#include <vector>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <csignal>
#include "support/test_support.hpp"
#include <algorithm>
#include <span>
#include <string_view>
#include <platforms/posix/apps.h>
#include <uORB/uORBManager.hpp>
#include <px4_platform_common/param.h>

// This standalone executable has no PX4 shell command registry.
void init_app_map(apps_map_type &) {}

void list_builtins(apps_map_type &) {}

namespace
{
std::uint64_t watchdog_calls{};
std::uint32_t watchdog_delay{};
formal_eskf::test::Context * active_test{};
char const * trace_path{};
unsigned publications{};
FILE * trace_file{};
std::vector<perf_counter_t> module_perf_counters;
std::mutex module_perf_mutex;
thread_local std::size_t failed_topic_allocation_size{};

void trace_bytes(void const * data, std::size_t size)
{
    auto const * bytes = static_cast<unsigned char const *>(data);
    for (std::size_t i = 0; i < size; ++i)
    {
        std::fprintf(trace_file, "%02x", bytes[i]);
    }

    std::fputc('\n', trace_file);
}

template <typename Matrix> bool same_bits(Matrix const & a, Matrix const & b)
{
    using bytes_type = std::array<std::byte, sizeof(typename Matrix::value_type)>;
    for (std::size_t row = 0U; row < Matrix::row_count; ++row)
    {
        for (std::size_t column = 0U; column < Matrix::column_count; ++column)
        {
            if (std::bit_cast<bytes_type>(a(row, column)) != std::bit_cast<bytes_type>(b(row, column)))
            {
                return false;
            }
        }
    }

    return true;
}

// Snapshot the actual object representation when a transaction must not write
// an owner at all. Do not compare independently copied objects' padding.
template <typename T> std::array<std::byte, sizeof(T)> object_bytes(T const & object)
{
    std::array<std::byte, sizeof(T)> result;
    std::memcpy(result.data(), &object, sizeof(object));
    return result;
}

// Independent forward geometry oracle. No production inverse or frame transform.
matrix::Vector3<double> oracle_ecef(double latitude, double longitude, double height)
{
    long double const lat = latitude * std::numbers::pi_v<long double> / 180;
    long double const lon = longitude * std::numbers::pi_v<long double> / 180;
    constexpr long double a = 6378137.L, f = 1.L / 298.257223563L;
    constexpr long double e2 = f * (2 - f);
    long double const N = a / std::sqrt(1 - e2 * std::sin(lat) * std::sin(lat));
    return {double((N + height) * std::cos(lat) * std::cos(lon)), double((N + height) * std::cos(lat) * std::sin(lon)),
            double((N * (1 - e2) + height) * std::sin(lat))};
}

matrix::SquareMatrix<double, 3> oracle_ned(double latitude, double longitude)
{
    double const lat = latitude * std::numbers::pi / 180;
    double const lon = longitude * std::numbers::pi / 180;
    matrix::SquareMatrix<double, 3> result;
    result(0, 0) = -std::sin(lat) * std::cos(lon);
    result(0, 1) = -std::sin(lat) * std::sin(lon);
    result(0, 2) = std::cos(lat);
    result(1, 0) = -std::sin(lon);
    result(1, 1) = std::cos(lon);
    result(1, 2) = 0;
    result(2, 0) = -std::cos(lat) * std::cos(lon);
    result(2, 1) = -std::cos(lat) * std::sin(lon);
    result(2, 2) = -std::sin(lat);
    return result;
}

} // namespace

std::uint64_t formal_eskf::testing::clock_us = 1000000U;
formal_eskf::testing::DependencyFailures formal_eskf::testing::dependency_failures;
thread_local std::atomic<bool> * formal_eskf::testing::module_lock_probe{};

unsigned formal_eskf::testing::live_module_perf_counters()
{
    std::lock_guard guard(module_perf_mutex);
    return static_cast<unsigned>(module_perf_counters.size());
}

formal_eskf::testing::ImuFixture::ImuFixture()
{
    expect(filter.init(), "initialize the real module");
    imu.delta_angle_dt = imu.delta_velocity_dt = formal_eskf::px4::profile::input_period_us;
    imu.delta_velocity[2] = float(-9.80665 * imu.delta_velocity_dt * 1e-6);
    imu.accel_device_id = 41;
    imu.gyro_device_id = 43;
    imu.accel_calibration_count = 17;
    imu.gyro_calibration_count = 19;
    step();
    expect(filter.m_session.initialized(), "seed through uORB and Run");
}

void formal_eskf::testing::ImuFixture::step(std::uint32_t elapsed_us)
{
    imu.timestamp_sample += elapsed_us;
    imu.timestamp = imu.timestamp_sample + 500;
    clock_us = imu.timestamp_sample + 700;
    expect(publication.publish(imu), "publish an IMU interval");
    filter.Run();
}

void formal_eskf::testing::expect(bool condition, char const * description)
{
    active_test->expect(condition, "px4", description);
}

// Time/timer dispatch and explicitly injected resource failures are controlled. Numerical code, messages,
// uORB storage/subscriptions and the production Run() implementation are real.
// The work-queue manager is intentionally stopped: PX4 reports its unavailable
// queue during construction, and this fixture invokes each tick synchronously.
// Real scheduler startup and forced-timeout shutdown remain outside this fixture.
// Separate cases exercise the snapshot protocol and the normal module lifecycle lock.
extern "C" hrt_abstime __wrap_hrt_absolute_time() { return clock_us; }

extern "C" void __wrap_hrt_call_after(hrt_call *, hrt_abstime delay, hrt_callout, void *)
{
    ++watchdog_calls;
    watchdog_delay = static_cast<std::uint32_t>(delay);
}

extern "C" void __wrap_hrt_cancel(hrt_call *) {}

// This fixture queues no timers; actual synchronous cancellation is exercised by SchedulingTest.
extern "C" bool __wrap_hrt_cancel_sync(hrt_call *) { return true; }

// Resource tests inject returned dependency errors; all normal calls use the
// actual PX4 implementation. Injection is disabled during concurrent tests.
extern "C" int __real_pthread_mutex_init(pthread_mutex_t *, pthread_mutexattr_t const *);

extern "C" int __wrap_pthread_mutex_init(pthread_mutex_t * mutex, pthread_mutexattr_t const * attr)
{
    return mutex == dependency_failures.init_mutex ? ENOMEM : __real_pthread_mutex_init(mutex, attr);
}

extern "C" int __real_pthread_mutex_lock(pthread_mutex_t *);

extern "C" int __wrap_pthread_mutex_lock(pthread_mutex_t * mutex)
{
    if (mutex == &px4_modules_mutex && formal_eskf::testing::module_lock_probe != nullptr)
    {
        formal_eskf::testing::module_lock_probe->store(true);
    }
    return mutex == dependency_failures.lock_mutex ? EINVAL : __real_pthread_mutex_lock(mutex);
}

extern "C" int __real_pthread_mutex_trylock(pthread_mutex_t *);

extern "C" int __wrap_pthread_mutex_trylock(pthread_mutex_t * mutex)
{
    return mutex == dependency_failures.trylock_mutex ? EINVAL : __real_pthread_mutex_trylock(mutex);
}

extern "C" int __real__ZN4uORB7Manager11orb_publishEPK12orb_metadataPvPKv(orb_id_t, orb_advert_t, void const *);

extern "C" int __wrap__ZN4uORB7Manager11orb_publishEPK12orb_metadataPvPKv(orb_id_t topic, orb_advert_t handle,
                                                                          void const * data)
{
    if (topic == dependency_failures.publication)
    {
        return PX4_ERROR;
    }
    // Limit allocator failure to the actual data write for one chosen topic.
    failed_topic_allocation_size = topic == dependency_failures.first_write ? topic->o_size * topic->o_queue : 0;
    int const result = __real__ZN4uORB7Manager11orb_publishEPK12orb_metadataPvPKv(topic, handle, data);
    failed_topic_allocation_size = 0;
    return result;
}

extern "C" void * __real__ZnwmRKSt9nothrow_t(std::size_t, std::nothrow_t const &);

extern "C" void * __wrap__ZnwmRKSt9nothrow_t(std::size_t size, std::nothrow_t const & tag)
{
    return dependency_failures.allocation ? nullptr : __real__ZnwmRKSt9nothrow_t(size, tag);
}

extern "C" perf_counter_t __real_perf_alloc(perf_counter_type, char const *);

extern "C" perf_counter_t __wrap_perf_alloc(perf_counter_type type, char const * name)
{
    if (dependency_failures.perf ||
        (dependency_failures.perf_name != nullptr && std::strcmp(dependency_failures.perf_name, name) == 0))
    {
        return nullptr;
    }
    auto counter = __real_perf_alloc(type, name);
    if (counter != nullptr && std::string_view(name).starts_with("formal_eskf:"))
    {
        std::lock_guard guard(module_perf_mutex);
        module_perf_counters.push_back(counter);
    }
    return counter;
}

extern "C" void __real_perf_free(perf_counter_t);

extern "C" void __wrap_perf_free(perf_counter_t counter)
{
    {
        std::lock_guard guard(module_perf_mutex);
        auto const found = std::find(module_perf_counters.begin(), module_perf_counters.end(), counter);
        if (found != module_perf_counters.end())
        {
            module_perf_counters.erase(found);
        }
    }
    __real_perf_free(counter);
}

extern "C" bool __real__ZN4uORB7Manager17register_callbackEPvPNS_20SubscriptionCallbackE(void *,
                                                                                         uORB::SubscriptionCallback *);

extern "C" bool
__wrap__ZN4uORB7Manager17register_callbackEPvPNS_20SubscriptionCallbackE(void * node,
                                                                         uORB::SubscriptionCallback * callback)
{
    if (dependency_failures.callback)
    {
        ++dependency_failures.callback_failures;
        return false;
    }
    return __real__ZN4uORB7Manager17register_callbackEPvPNS_20SubscriptionCallbackE(node, callback);
}

extern "C" void * __real_malloc(std::size_t);
extern "C" void * __real_calloc(std::size_t, std::size_t);

extern "C" void * __wrap_malloc(std::size_t size)
{
    if (failed_topic_allocation_size != 0 && size == failed_topic_allocation_size)
    {
        failed_topic_allocation_size = 0;
        ++dependency_failures.allocation_failures;
        return nullptr;
    }
    return __real_malloc(size);
}

extern "C" void * __wrap_calloc(std::size_t count, std::size_t size)
{
    // GCC may combine the pinned uORB malloc + memset into calloc.
    if (failed_topic_allocation_size != 0 && size != 0 && count <= SIZE_MAX / size &&
        count * size == failed_topic_allocation_size)
    {
        failed_topic_allocation_size = 0;
        ++dependency_failures.allocation_failures;
        return nullptr;
    }
    return __real_calloc(count, size);
}

class formal_eskf::testing::InsSessionTest
{
public:
    static void fuse_mag(FormalEskf & filter)
    {
        auto & session = filter.m_session;
        session.begin_magnetic();
        std::optional<FormalEskf::magnetic_model_type::sample_type> model;
        if (!session.m_fault && session.model_request().required)
        {
            model = filter.lookup_magnetic_model(session.model_request());
        }

        session.complete_magnetic(model);
        session.m_phase = FormalEskf::session_type::Phase::idle;
        session.m_model_request = {};
        filter.update_innovations();
    }

    static void update_magnetic_model(FormalEskf & filter)
    {
        auto & session = filter.m_session;
        session.m_model_request = {};
        session.prepare_magnetic_model();
        if (!session.m_fault && session.model_request().required)
        {
            session.apply_magnetic_model(filter.lookup_magnetic_model(session.model_request()));
        }

        session.m_model_request = {};
        session.m_phase = FormalEskf::session_type::Phase::idle;
    }

    static constexpr unsigned profile_ticks(unsigned milliseconds)
    {
        return milliseconds * 1000U / formal_eskf::px4::profile::input_period_us;
    }

    InsSessionTest()
    {
        clock_us += 100000000U;
        m_sample.timestamp_sample = clock_us;
        m_sample.delta_angle_dt = m_sample.delta_velocity_dt = formal_eskf::px4::profile::input_period_us;
        m_sample.delta_velocity[2] = float(-9.80665 * m_sample.delta_velocity_dt * 1e-6);
        m_sample.accel_device_id = 101U;
        m_sample.gyro_device_id = 102U;
        expect(m_filter.init(), "module startup parameters and callback registration");

        for (std::size_t i = 0U; i < m_topics.size(); ++i)
        {
            m_outputs[i] = orb_subscribe(m_topics[i]);
            expect(m_outputs[i] >= 0, "subscribe to estimator output");
        }

        capture_outputs(false);
    }

    ~InsSessionTest()
    {
        for (int subscription : m_outputs)
        {
            orb_unsubscribe(subscription);
        }
    }

    void capture_outputs(bool record = true)
    {
        for (std::size_t i = 0U; i < m_topics.size(); ++i)
        {
            bool updated = false;
            expect(orb_check(m_outputs[i], &updated) == 0, "read output publication status");

            if (!updated)
            {
                continue;
            }

            std::array<unsigned char, 512U> message{};
            expect(m_topics[i]->o_size <= message.size(), "topic fits bounded capture storage");

            if (m_topics[i]->o_size > message.size())
            {
                std::abort();
            }

            expect(orb_copy(m_topics[i], m_outputs[i], message.data()) == 0, "copy actual uORB output");

            if (record)
            {
                ++publications;
                if (trace_file != nullptr)
                {
                    std::fprintf(trace_file, "%s ", m_topics[i]->o_name);
                    trace_bytes(message.data(), m_topics[i]->o_size_no_padding);
                }
            }
        }
    }

    void tick()
    {
        clock_us = m_sample.timestamp_sample;
        m_sample.timestamp = clock_us;
        sensor_gps_s gps{};
        gps.timestamp = clock_us;
        gps.timestamp_sample = clock_us;
        gps.device_id = m_gps_device;
        gps.fix_type = 3U;
        gps.satellites_used = 12U;
        gps.latitude_deg = m_latitude_deg;
        gps.longitude_deg = m_longitude_deg;
        gps.altitude_msl_m = m_gps_altitude;
        gps.altitude_ellipsoid_m = m_gps_altitude + 47.;
        gps.hdop = 0.7f;
        gps.vdop = 0.9f;
        gps.eph = 0.7f;
        gps.epv = m_gps_vertical_accuracy;
        gps.s_variance_m_s = 0.2f;
        gps.vel_ned_valid = m_gps_velocity_valid;
        if (m_send_gps)
        {
            m_gps_pub.publish(gps);
        }

        vehicle_magnetometer_s mag{};
        mag.timestamp = clock_us;
        mag.timestamp_sample = clock_us;
        mag.device_id = m_mag_device;
        mag.calibration_count = m_mag_calibration;
        mag.magnetometer_ga[0] = 0.22f;
        mag.magnetometer_ga[1] = m_magnetic_east;
        mag.magnetometer_ga[2] = 0.43f;
        if (m_send_magnetic)
        {
            m_mag_pub.publish(mag);
        }

        vehicle_air_data_s baro{};
        baro.timestamp = clock_us;
        baro.timestamp_sample = clock_us;
        baro.baro_device_id = m_baro_device;
        baro.baro_alt_meter = m_baro_altitude;
        if (m_send_barometer)
        {
            m_baro_pub.publish(baro);
        }

        vehicle_land_detected_s land{};
        land.timestamp = clock_us;
        land.landed = m_landed;
        land.at_rest = m_at_rest;
        land.in_ground_effect = m_in_ground_effect;
        if (m_send_land)
        {
            m_land_pub.publish(land);
        }

        vehicle_status_s vehicle{};
        vehicle.timestamp = clock_us;
        vehicle.arming_state = m_armed ? vehicle_status_s::ARMING_STATE_ARMED : vehicle_status_s::ARMING_STATE_DISARMED;
        vehicle.vehicle_type =
            m_fixed_wing ? vehicle_status_s::VEHICLE_TYPE_FIXED_WING : vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
        if (m_send_status)
        {
            m_status_pub.publish(vehicle);
        }

        m_imu_pub.publish(m_sample);
        auto const calls = watchdog_calls;
        m_filter.Run();
        capture_outputs();
        expect(watchdog_calls == calls + 1U && watchdog_delay == 20000U, "Run schedules the 20 ms watchdog");
    }

    static void staged_consumers()
    {
        InsSessionTest test;
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        for (unsigned i = 0; i < profile_ticks(60000); ++i)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
        }

        auto const cap = test.m_filter.m_session.capabilities(clock_us);
        expect(cap.attitude.available && !cap.heading.available && !cap.horizontal_position.available,
               "real module cold start supports tilt without external aiding");

        auto const mode = param_find("SENS_IMU_MODE");
        int32_t saved{}, single = 1;
        param_get(mode, &saved);
        param_set_no_notification(mode, &single);
        vehicle_status_s vehicle{};
        vehicle.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
        vehicle.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
        vehicle.nav_state = vehicle_status_s::NAVIGATION_STATE_STAB;
        Context context{vehicle};
        EstimatorChecks estimator;
        ModeChecks modes;
        OffboardChecks offboard;
        uORB::Publication<offboard_control_mode_s> offboard_pub{ORB_ID(offboard_control_mode)};
        failsafe_flags_s flags{};
        mode_util::getModeRequirements(vehicle.vehicle_type, flags);
        auto verify_modes = [&](bool attitude_valid, bool height_valid, bool position_valid)
        {
            Report report{flags};
            estimator.checkAndReport(context, report);
            offboard_control_mode_s request{};
            request.timestamp = clock_us;
            request.position = true;
            offboard_pub.publish(request);
            offboard.checkAndReport(context, report);
            modes.checkAndReport(context, report);
            auto const allowed = static_cast<std::uint32_t>(report.armingCheckResults().can_run);
            expect(flags.attitude_invalid != attitude_valid && flags.local_position_invalid != position_valid &&
                       flags.local_altitude_invalid != height_valid,
                   "actual EstimatorChecks independently admits tilt, altitude and positioning");
            expect(((allowed & (1U << vehicle_status_s::NAVIGATION_STATE_STAB)) != 0) == attitude_valid &&
                       ((allowed & (1U << vehicle_status_s::NAVIGATION_STATE_POSCTL)) != 0) == position_valid &&
                       ((allowed & (1U << vehicle_status_s::NAVIGATION_STATE_ALTCTL)) != 0) == height_valid &&
                       ((allowed & (1U << vehicle_status_s::NAVIGATION_STATE_OFFBOARD)) != 0) == position_valid &&
                       flags.offboard_control_signal_lost != position_valid,
                   "actual mode and position-Offboard checks admit only real staged capabilities");
        };
        uORB::Publication<vehicle_angular_velocity_s> angular_pub{ORB_ID(vehicle_angular_velocity)};
        vehicle_angular_velocity_s angular{};
        angular.timestamp = angular.timestamp_sample = clock_us;
        angular_pub.publish(angular); // Independent sensors-module output, not an ESKF health override.
        verify_modes(true, false, false);

        // Expose the inherited virtual dispatch only, without changing upstream
        // implementation/access or duplicating its control law.
        struct ControlledAttitude : MulticopterAttitudeControl
        {
            using ::px4::WorkItem::Run;
        };

        ControlledAttitude controller;
        uORB::Publication<vehicle_control_mode_s> control_pub{ORB_ID(vehicle_control_mode)};
        uORB::Publication<manual_control_setpoint_s> manual_pub{ORB_ID(manual_control_setpoint)};
        uORB::Subscription rates_sub{ORB_ID(vehicle_rates_setpoint)};
        vehicle_rates_setpoint_s rates{};
        rates_sub.copy(&rates); // Retire any previous consumer output.
        vehicle_control_mode_s control{};
        control.timestamp = clock_us;
        control.flag_control_attitude_enabled = control.flag_control_manual_enabled = true;
        control_pub.publish(control);
        manual_control_setpoint_s manual{};
        manual.timestamp = clock_us;
        manual.valid = true;
        manual.throttle = .5f;
        manual.roll = .1f;
        manual_pub.publish(manual);
        controller.Run();
        expect(rates_sub.update(&rates) && std::isfinite(rates.roll) && std::isfinite(rates.pitch) &&
                   std::isfinite(rates.yaw) && rates.timestamp == clock_us,
               "pinned multicopter attitude controller consumes tilt-only output and emits finite rates");

        // The controller must consume a real first-heading reset, not a test
        // replay of a fabricated quaternion/counter message.
        manual.roll = 0;
        manual.timestamp = clock_us;
        manual_pub.publish(manual);
        test.m_send_magnetic = true;
        test.m_magnetic_east = .15f;
        auto const reset_count = test.m_filter.m_session.resets().attitude_count;
        unsigned reset_publications = 0;
        bool check_next_rate = false;
        uORB::Subscription attitude_sub{ORB_ID(vehicle_attitude)};
        vehicle_attitude_s attitude{};
        attitude_sub.copy(&attitude);
        auto previous_count = attitude.quat_reset_counter;
        for (unsigned i = 0; i < profile_ticks(4000); ++i)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            controller.Run();
            if (check_next_rate)
            {
                expect(rates_sub.copy(&rates) && std::abs(rates.yaw) < 1e-3f,
                       "heading reset leaves no persistent yaw control error on the following update");

                check_next_rate = false;
            }

            if (attitude_sub.update(&attitude) && attitude.quat_reset_counter != previous_count)
            {
                ++reset_publications;
                previous_count = attitude.quat_reset_counter;
                rates_sub.copy(&rates);
                expect(std::abs(rates.yaw) < 1e-3f,
                       "manual heading reset preserves the physical target on its first consumed update");

                check_next_rate = true;
            }
        }

        expect(test.m_filter.m_session.resets().attitude_count == reset_count + 1 && reset_publications == 1,
               "real magnetic acquisition delivers one reset to the patched attitude consumer");

        auto advance = [&](unsigned count)
        {
            for (unsigned i = 0; i < count; ++i)
            {
                test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
                test.tick();
                angular.timestamp = angular.timestamp_sample = clock_us;
                angular_pub.publish(angular);
            }
        };
        test.m_send_barometer = true;
        advance(profile_ticks(12000));
        verify_modes(true, true, false);
        auto const relative = test.m_filter.m_session.capabilities(clock_us);
        expect(relative.vertical_position.available && !relative.vertical_velocity.available &&
                   !relative.msl_altitude.available,
               "relative barometer permits PX4 altitude support without fabricated velocity or MSL");

        test.m_send_gps = true;
        advance(profile_ticks(60000));
        verify_modes(true, true, true);
        expect(test.m_filter.m_session.capabilities(clock_us).global_position.available,
               "genuine qualified GNSS and heading attach full navigation without estimator restart");

        test.m_send_gps = test.m_send_magnetic = false;
        advance(profile_ticks(12000));
        verify_modes(true, true, false);
        expect(!test.m_filter.m_session.capabilities(clock_us).heading.available,
               "loss of referenced heading and GNSS preserves tilt and independent barometric altitude");

        test.m_send_gps = test.m_send_magnetic = true;
        advance(profile_ticks(60000));
        verify_modes(true, true, true);
        clock_us += 1000001;
        verify_modes(false, false, false);
        param_set_no_notification(mode, &saved);
    }

    static void consumer_accuracy(bool velocity)
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        vehicle_status_s vehicle{};
        vehicle.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
        vehicle.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
        Context context{vehicle};
        float limit{};
        param_get(param_find(velocity ? "COM_VEL_FS_EVH" : "COM_POS_FS_EPH"), &limit);
        expect(limit > 0 && std::isfinite(limit), "real configured consumer accuracy threshold");
        uORB::Publication<vehicle_angular_velocity_s> angular_pub{ORB_ID(vehicle_angular_velocity)};
        vehicle_angular_velocity_s angular{};
        angular.timestamp = angular.timestamp_sample = clock_us;
        angular_pub.publish(angular);
        uORB::Publication<offboard_control_mode_s> request_pub{ORB_ID(offboard_control_mode)};
        offboard_control_mode_s request{};
        request.timestamp = clock_us;
        request.position = !velocity;
        request.velocity = velocity;
        request_pub.publish(request);

        for (bool previously_valid : {false, true})
        {
            float const boundary = previously_valid ? 2.5f * limit : limit;
            for (int side : {-1, 0, 1})
            {
                float const sigma = side == 0 ? boundary : std::nextafter(boundary, side < 0 ? 0.f : INFINITY);
                // A positive isotropic covariance block fixes the published float
                // uncertainty exactly; no integration runs on this boundary prior.
                std::size_t const first = velocity ? 3 : 0;
                for (std::size_t row = 0; row < 3; ++row)
                {
                    for (std::size_t column = 0; column < 3; ++column)
                    {
                        f.m_session.m_covariance(first + row, first + column) =
                            row == column ? double(sigma) * double(sigma) * .5 : 0.;
                    }
                }
                f.m_last_output = f.m_session.output_predictor().current().time_us - 10000;
                f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
                vehicle_local_position_s local{};
                orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
                expect((velocity ? local.evh : local.eph) == sigma && local.xy_valid && local.v_xy_valid,
                       "actual module publication reaches the selected binary32 boundary with valid aiding");

                EstimatorChecks estimator;
                // Previous failure predates the completed consumer probation.
                estimator._last_lpos_fail_time_us = estimator._last_lvel_fail_time_us =
                    estimator._last_lpos_relaxed_fail_time_us = clock_us - 1000001;
                failsafe_flags_s flags{};
                mode_util::getModeRequirements(vehicle.vehicle_type, flags);
                flags.local_position_invalid = flags.local_velocity_invalid = !previously_valid;
                Report report{flags};
                estimator.setModeRequirementFlags(context, false, false, false, local, f.m_gps, flags, report);
                expect((velocity ? flags.local_velocity_invalid : flags.local_position_invalid) == (side >= 0),
                       "pinned consumer uses strict threshold and retained-valid 2.5x hysteresis");
                OffboardChecks offboard;
                ModeChecks modes;
                offboard.checkAndReport(context, report);
                modes.checkAndReport(context, report);
                auto const allowed = static_cast<std::uint32_t>(report.armingCheckResults().can_run);
                expect(((allowed & (1U << vehicle_status_s::NAVIGATION_STATE_OFFBOARD)) != 0) == (side < 0) &&
                           (allowed & (1U << vehicle_status_s::NAVIGATION_STATE_POSCTL)) != 0,
                       "requested Offboard accuracy is strict while manual Position uses relaxed position validity");
            }
        }

        // Exact consumer timing edges use the actual topic's sample, validity and
        // uncertainty. Only prior failure time is a declared consumer-state fixture.
        vehicle_local_position_s local{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        EstimatorChecks estimator;
        for (std::uint64_t probation : {999999ULL, 1000000ULL, 1000001ULL})
        {
            hrt_abstime last_failure = clock_us - probation;
            auto const original = last_failure;
            bool const valid = estimator.checkPosVelValidity(clock_us, local.xy_valid, local.eph, INFINITY,
                                                             local.timestamp, last_failure, false);
            expect(valid == (probation > 1000000) && last_failure == original,
                   "good data preserves failure time and recovers strictly after one second");
        }
        for (std::uint64_t age : {999999ULL, 1000000ULL, 1000001ULL})
        {
            hrt_abstime last_failure = 0;
            auto const now = local.timestamp + age;
            bool const valid = estimator.checkPosVelValidity(now, local.xy_valid, local.eph, INFINITY, local.timestamp,
                                                             last_failure, true);
            expect(valid == (age <= 1000000) && last_failure == (age > 1000000 ? now : 0),
                   "paused actual publication is stale strictly after one second and records the failure epoch");
        }
    }

    static void consumer_external_heading(int relative_time)
    {
        InsSessionTest test;
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        for (unsigned tick = 0; tick < profile_ticks(12000); ++tick)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
        }
        expect(test.m_filter.m_session.capabilities(clock_us).attitude.available &&
                   !test.m_filter.m_session.heading_aligned(),
               "real tilt-only initialization precedes heading");

        struct ControlledAttitude : MulticopterAttitudeControl
        {
            using ::px4::WorkItem::Run;
        };

        ControlledAttitude controller;
        uORB::Publication<vehicle_control_mode_s> mode_pub{ORB_ID(vehicle_control_mode)};
        uORB::Publication<vehicle_attitude_setpoint_s> target_pub{ORB_ID(vehicle_attitude_setpoint)};
        vehicle_control_mode_s mode{};
        mode.timestamp = clock_us;
        mode.flag_control_attitude_enabled = true;
        mode_pub.publish(mode);
        controller.Run();
        uORB::Subscription attitude_sub{ORB_ID(vehicle_attitude)};
        vehicle_attitude_s attitude{};
        attitude_sub.copy(&attitude);
        auto const old_counter = attitude.quat_reset_counter;
        test.m_send_magnetic = true;
        test.m_magnetic_east = .15f;
        bool observed = false;
        for (unsigned tick = 0; tick < profile_ticks(6000) && !observed; ++tick)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            if (!attitude_sub.update(&attitude) || attitude.quat_reset_counter == old_counter)
            {
                controller.Run();
                continue;
            }
            observed = true;
            vehicle_attitude_setpoint_s target{};
            target.timestamp =
                relative_time < 0 ? attitude.timestamp - 1 : attitude.timestamp + static_cast<unsigned>(relative_time);
            matrix::Quatf const requested(matrix::Eulerf(.2f, -.1f, .4f));
            requested.copyTo(target.q_d);
            target.thrust_body[2] = -.5f;
            expect(target_pub.publish(target), "external setpoint uses the real topic");
            controller.Run();
            matrix::Quatf const expected =
                relative_time < 0 ? matrix::Quatf(attitude.delta_q_reset) * requested : requested;
            auto const & actual = controller._attitude_control._attitude_setpoint_q;
            expect(std::abs(actual.dot(expected)) > 1.f - 2e-6f &&
                       controller._quat_reset_counter == attitude.quat_reset_counter,
                   "real heading acquisition adjusts only an older external attitude target");
            auto const retained = actual;
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            controller.Run();
            expect(controller._attitude_control._attitude_setpoint_q == retained,
                   "next actual update cannot apply the same reset to the external target again");
        }
        expect(observed, "actual magnetic producer delivered the first-heading reset");
    }

    static void consumer_reset_matrix()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        // Counter rollover is an explicit prior. Both following events use the
        // production output transaction, not fabricated published reset messages.
        session.m_resets = {};
        session.m_resets.position_count = session.m_resets.velocity_count = session.m_resets.height_count = 255;
        session.m_resets.vertical_velocity_count = session.m_resets.attitude_count = 255;
        session.m_resets.odometry_count = 254;
        auto publish = [&]()
        {
            f.m_last_output = session.output_predictor().current().time_us - 10000;
            ++clock_us;
            f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
            vehicle_local_position_s local{};
            orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
            return local;
        };
        auto const before = publish();
        auto const body_before = session.body_output();
        FormalEskf::quaternion_type delta;
        expect(formal_eskf::succeeded(formal_eskf::so3::exp(FormalEskf::vector3(0., 0., .3), 1e-6, delta)),
               "nonzero heading transaction");
        expect(session.reset_output(delta, FormalEskf::vector3(.2, -.3, .4), FormalEskf::vector3(1., -2., .5),
                                    {.attitude = true,
                                     .horizontal_position = true,
                                     .velocity = true,
                                     .vertical_velocity = true,
                                     .height_count = 1}),
               "first production reset");
        auto const wrapped = publish();
        expect(wrapped.xy_reset_counter == 0 && wrapped.z_reset_counter == 0 && wrapped.vxy_reset_counter == 0 &&
                   wrapped.vz_reset_counter == 0 && wrapped.heading_reset_counter == 0 &&
                   session.resets().odometry_count == 0,
               "all byte counters wrap through zero on the real transaction");
        expect(session.reset_output(delta, FormalEskf::vector3(-.1, .2, -.3), FormalEskf::vector3(-.2, .3, -.1),
                                    {.attitude = true,
                                     .horizontal_position = true,
                                     .velocity = true,
                                     .vertical_velocity = true,
                                     .height_count = 1}),
               "second same-epoch production reset");
        auto const combined = publish();
        auto const body_after = session.body_output();
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            double const dp = body_after.position_n(axis) - body_before.position_n(axis);
            double const dv = body_after.velocity_n(axis) - body_before.velocity_n(axis);
            expect(std::abs(double(axis == 2 ? combined.delta_z : combined.delta_xy[axis]) - dp) < 2e-6 &&
                       std::abs(double(axis == 2 ? combined.delta_vz : combined.delta_vxy[axis]) - dv) < 2e-7,
                   "published same-epoch deltas retain net signed physical changes");
        }
        expect(combined.xy_reset_counter == 1 && combined.z_reset_counter == 1 && combined.vxy_reset_counter == 1 &&
                   combined.vz_reset_counter == 1 && combined.heading_reset_counter == 1 &&
                   session.resets().odometry_count == 2,
               "multiple resets retain distinct counters and aggregate odometry count");
        for (auto const & message : {wrapped, combined})
        {
            for (int relative_time : {-1, 0, 1, 2})
            {
                MulticopterPositionControl controller;
                trajectory_setpoint_s target{};
                controller.adjustSetpointForEKFResets(before, target);
                controller._vel_xy_lp_filter.reset(matrix::Vector2f(.7f, -.8f));
                controller._vel_z_lp_filter.reset(.9f);
                target.timestamp = relative_time == 2  ? 0
                                   : relative_time < 0 ? message.timestamp - 1
                                                       : message.timestamp + static_cast<unsigned>(relative_time);
                target.position[0] = 2.f;
                target.position[1] = -3.f;
                target.position[2] = .4f;
                target.velocity[0] = -.2f;
                target.velocity[1] = .3f;
                target.velocity[2] = -.4f;
                target.yaw = 3.f;
                auto const prior = target;
                controller.adjustSetpointForEKFResets(message, target);
                bool const old = relative_time < 0;
                for (std::size_t axis = 0; axis < 3; ++axis)
                {
                    float const dp = axis == 2 ? message.delta_z : message.delta_xy[axis];
                    float const dv = axis == 2 ? message.delta_vz : message.delta_vxy[axis];
                    expect(target.position[axis] == prior.position[axis] + (old ? dp : 0.f) &&
                               target.velocity[axis] == prior.velocity[axis] + (old ? dv : 0.f),
                           "pinned position controller shifts only a nonzero older setpoint");
                }
                float const expected_yaw =
                    old ? std::atan2(std::sin(3.f + message.delta_heading), std::cos(3.f + message.delta_heading))
                        : 3.f;
                expect(std::abs(target.yaw - expected_yaw) < 1e-6f &&
                           controller._vel_xy_lp_filter.getState()(0) == .7f + message.delta_vxy[0] &&
                           controller._vel_xy_lp_filter.getState()(1) == -.8f + message.delta_vxy[1] &&
                           controller._vel_z_lp_filter.getState() == .9f + message.delta_vz,
                       "yaw wraps and velocity filter resets independently of setpoint age");
                auto const once = object_bytes(target);
                auto const filter_xy = controller._vel_xy_lp_filter.getState();
                auto const filter_z = controller._vel_z_lp_filter.getState();
                controller.adjustSetpointForEKFResets(message, target);
                expect(object_bytes(target) == once && controller._vel_xy_lp_filter.getState() == filter_xy &&
                           controller._vel_z_lp_filter.getState() == filter_z,
                       "duplicate message cannot reapply reset to target or filters");
            }
        }
    }

    static void consumer_recovery()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        test.m_send_gps = test.m_send_barometer = false;
        for (unsigned tick = 0; tick < profile_ticks(10000); ++tick)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
        }
        expect(!session.gnss_state().lifecycle.state().horizontal_position.active &&
                   !session.gnss_state().lifecycle.state().velocity.active &&
                   !session.capabilities(clock_us).vertical_position.available,
               "real publisher outages expire independent navigation groups before recovery");

        // Explicit drifting prior supplies distinguishable recovery deltas; the
        // receipt, qualification, selected sample and reset are production work.
        auto const dp = FormalEskf::vector3(1., -2., .8);
        auto const dv = FormalEskf::vector3(.4, -.3, .2);
        session.m_state.p_n = session.m_state.p_n + dp;
        session.m_state.v_n = session.m_state.v_n + dv;
        expect(session.m_output.apply_reset({}, dv, dp), "declared drift affects both retained state horizons");
        using Group = FormalEskf::session_type::Group;
        auto const pos_resets = session.report(Group::gnss_position).counts.resets;
        auto const vel_resets = session.report(Group::gnss_velocity).counts.resets;
        auto const height_resets = session.report(Group::gnss_height).counts.resets;
        uORB::Subscription local_sub{ORB_ID(vehicle_local_position)};
        vehicle_local_position_s previous{};
        local_sub.copy(&previous);
        MulticopterPositionControl controller;
        trajectory_setpoint_s target{};
        controller.adjustSetpointForEKFResets(previous, target);
        target.timestamp = clock_us;
        target.position[0] = 3.f;
        target.position[1] = -4.f;
        target.position[2] = .5f;
        target.velocity[0] = -.3f;
        target.velocity[1] = .4f;
        target.velocity[2] = -.5f;
        target.yaw = .1f;
        bool xy = false, z = false, vxy = false, vz = false;
        test.m_send_gps = true;
        for (unsigned tick = 0; tick < profile_ticks(10000) && !(xy && z && vxy && vz); ++tick)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            vehicle_local_position_s local{};
            if (!local_sub.update(&local))
            {
                continue;
            }
            auto const prior = target;
            controller.adjustSetpointForEKFResets(local, target);
            bool const p = local.xy_reset_counter != previous.xy_reset_counter;
            bool const h = local.z_reset_counter != previous.z_reset_counter;
            bool const v = local.vxy_reset_counter != previous.vxy_reset_counter;
            bool const w = local.vz_reset_counter != previous.vz_reset_counter;
            expect(target.position[0] == prior.position[0] + (p ? local.delta_xy[0] : 0.f) &&
                       target.position[1] == prior.position[1] + (p ? local.delta_xy[1] : 0.f) &&
                       target.position[2] == prior.position[2] + (h ? local.delta_z : 0.f) &&
                       target.velocity[0] == prior.velocity[0] + (v ? local.delta_vxy[0] : 0.f) &&
                       target.velocity[1] == prior.velocity[1] + (v ? local.delta_vxy[1] : 0.f) &&
                       target.velocity[2] == prior.velocity[2] + (w ? local.delta_vz : 0.f),
                   "actual controller consumes every delivered sensor-recovery delta once");
            xy |= p;
            z |= h;
            vxy |= v;
            vz |= w;
            auto const once = object_bytes(target);
            controller.adjustSetpointForEKFResets(local, target);
            expect(object_bytes(target) == once, "duplicate recovery message cannot shift the target twice");
            previous = local;
        }
        expect(xy && z && vxy && vz && !session.fault() &&
                   session.report(Group::gnss_position).counts.resets > pos_resets &&
                   session.report(Group::gnss_velocity).counts.resets > vel_resets &&
                   session.report(Group::gnss_height).counts.resets > height_resets,
               "genuine qualified position/height/velocity recovery supplies every observed controller reset");
    }

    static void consumer_fault_restart()
    {
        std::int32_t const single = 1;
        param_set_no_notification(param_find("SENS_IMU_MODE"), &single);
        vehicle_status_s vehicle{};
        vehicle.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
        vehicle.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
        Context context{vehicle};
        EstimatorChecks estimator;
        ModeChecks modes;
        failsafe_flags_s flags{};
        mode_util::getModeRequirements(vehicle.vehicle_type, flags);
        uORB::Publication<vehicle_angular_velocity_s> angular_pub{ORB_ID(vehicle_angular_velocity)};
        auto check = [&](bool valid)
        {
            vehicle_angular_velocity_s angular{};
            angular.timestamp = angular.timestamp_sample = clock_us;
            angular_pub.publish(angular); // Sensor-rate service stays independent of estimator failure.
            Report report{flags};
            estimator.checkAndReport(context, report);
            modes.checkAndReport(context, report);
            expect(flags.attitude_invalid != valid && flags.local_position_invalid != valid &&
                       flags.local_altitude_invalid != valid,
                   "actual consumer capabilities match retained-topic freshness or fresh initialization");
            auto const allowed = static_cast<std::uint32_t>(report.armingCheckResults().can_run);
            for (auto mode : {vehicle_status_s::NAVIGATION_STATE_STAB, vehicle_status_s::NAVIGATION_STATE_ALTCTL,
                              vehicle_status_s::NAVIGATION_STATE_POSCTL})
            {
                expect(((allowed & (1U << mode)) != 0) == valid,
                       "pinned mode checks withdraw and restore each corresponding service");
            }
        };
        {
            InsSessionTest test;
            test.warmup();
            check(true);
            auto const epoch = test.m_filter.m_session.fusion_time_us();
            test.m_sample.delta_angle[0] = NAN;
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            expect(test.m_filter.m_session.fault() && test.m_filter.m_session.fusion_time_us() == epoch,
                   "real input failure latches without a fabricated completed estimate");
            check(true); // Pinned consumer retains the last valid attitude/local messages until their age expires.
            // The consumer has its own publication-age timeout, even if the
            // estimator work queue can no longer dispatch a backup callback.
            uORB::Subscription attitude{ORB_ID(vehicle_attitude)};
            vehicle_attitude_s retained{};
            expect(attitude.copy(&retained) && retained.timestamp <= clock_us, "retain the last attitude stamp");
            clock_us = retained.timestamp + 1000001;
            check(false);
            expect(!attitude.updated(), "Commander expires the retained attitude without a new estimator message");
            test.m_filter.Run();
            check(false);
            test.m_sample.delta_angle[0] = 0.f;
            test.m_sample.timestamp_sample = clock_us + formal_eskf::px4::profile::input_period_us;
            test.tick();
            check(false);
            expect(test.m_filter.m_session.fault(), "new IMU data cannot reset the terminal fault");
        }
        {
            InsSessionTest restarted;
            check(false);
            restarted.warmup();
            check(true);
            expect(!restarted.m_filter.m_session.fault() && restarted.m_filter.m_session.tilt_alignment().aligned(),
                   "new owner must actually initialize before consumer capability returns");
        }
    }

    static void polar_heading_unavailable()
    {
        InsSessionTest test;
        test.m_latitude_deg = 85.;
        // Do not use warmup(), which declares an independent heading for
        // geometric-policy tests. Here the actual weak WMM field must fail.
        for (unsigned i = 0; i < 15000; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        auto const cap = test.m_filter.m_session.capabilities(clock_us);
        expect(cap.attitude.available && !cap.heading.available && !cap.geographic_attached,
               "weak near-pole model cannot manufacture heading or a geographic attachment");
    }

    static void staged_attachment_failure()
    {
        enum class Participant
        {
            geometry,
            covariance,
            height,
            history_epoch,
            output_geometry
        };
        for (auto participant : {Participant::geometry, Participant::covariance, Participant::height,
                                 Participant::history_epoch, Participant::output_geometry})
        {
            InsSessionTest test;
            test.warmup();
            auto & filter = test.m_filter;
            auto & session = filter.m_session;
            for (unsigned attempt = 0; attempt < 30 && session.m_gnss.sample.time_us == 0; ++attempt)
            {
                test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
                test.tick();
            }
            // Explicit transaction fixture: retain genuinely qualified source
            // owners/history, but remove the geographic attachment. Cold-start
            // composition is exercised separately through ordinary Run() calls.
            session.m_navigation_frame = {};
            uORB::Subscription attitude_sub{ORB_ID(vehicle_attitude)}, local_sub{ORB_ID(vehicle_local_position)},
                global_sub{ORB_ID(vehicle_global_position)}, odometry_sub{ORB_ID(vehicle_odometry)};
            auto publish_current = [&]
            {
                filter.m_last_output = 0; // Compare publications at the same sample epoch.
                filter.publish_attitude(clock_us);
                filter.publish({});
                filter.publish_status(clock_us);
            };
            publish_current();
            vehicle_attitude_s attitude{};
            vehicle_local_position_s local{};
            vehicle_global_position_s global{};
            vehicle_odometry_s odometry{};
            expect(attitude_sub.copy(&attitude) && local_sub.copy(&local) && global_sub.copy(&global) &&
                       odometry_sub.copy(&odometry),
                   "snapshot real publications before first-attachment fault injection");

            auto const state = session.m_state;
            auto const P = session.m_covariance;
            auto const height = session.m_height_aiding;
            auto const output_history = session.m_output.m_history.m_samples;
            auto const history_entries = session.m_output.m_history.entries();
            auto const history_oldest = session.m_output.m_history.get_oldest_index();
            auto const history_length = session.m_output.m_history.get_length();
            auto const output_current = session.m_output.current();
            auto const tracking = session.m_output.tracking_error();
            auto const feedback_time = session.m_output.fusion_time_us();
            auto const time = session.m_time_us;
            auto const latitude = session.m_gnss.input.sample.latitude_deg;
            auto const sensors = session.m_sensor_positions;
            switch (participant)
            {
            case Participant::geometry:
                session.m_gnss.input.sample.latitude_deg = 100;
                break;
            case Participant::covariance:
                session.m_covariance(0, 1) = NAN;
                break;
            case Participant::height:
                session.m_height_aiding =
                    FormalEskf::height_type{formal_eskf::px4::profile::height_parameters<FormalEskf::height_type>()};
                break;
            case Participant::history_epoch:
                ++session.m_time_us;
                break;
            case Participant::output_geometry:
                session.m_sensor_positions.imu_b(0) = 1e300;
                break;
            }

            auto const injected_P = session.m_covariance;
            expect(!session.attach_navigation() && !session.m_navigation_frame.initialized() &&
                       same_bits(session.m_state.p_n, state.p_n) && same_bits(session.m_state.v_n, state.v_n) &&
                       same_bits(session.m_state.b_a, state.b_a) && same_bits(session.m_state.b_g, state.b_g) &&
                       same_bits(session.m_state.q_nb.coefficients(), state.q_nb.coefficients()) &&
                       same_bits(session.m_covariance, injected_P),
                   "failed attachment participant commits neither geographic state nor covariance");
            auto same_output = [](auto const & a, auto const & b)
            {
                return a.time_us == b.time_us && a.start_time_us == b.start_time_us &&
                       a.angular_period_us == b.angular_period_us && same_bits(a.p_n, b.p_n) &&
                       same_bits(a.v_n, b.v_n) && same_bits(a.q_nb.coefficients(), b.q_nb.coefficients());
            };
            auto const & retained = session.m_output.m_history;
            expect(same_output(session.m_output.current(), output_current) && retained.entries() == history_entries &&
                       retained.get_oldest_index() == history_oldest && retained.get_length() == history_length &&
                       session.m_output.fusion_time_us() == feedback_time &&
                       same_bits(session.m_output.tracking_error().attitude_b, tracking.attitude_b) &&
                       same_bits(session.m_output.tracking_error().velocity_n, tracking.velocity_n) &&
                       same_bits(session.m_output.tracking_error().position_n, tracking.position_n),
                   "failed first attachment preserves current output, feedback and history ownership");
            for (std::size_t n = 0; n < history_entries; ++n)
            {
                auto const index = (history_oldest + n) % history_length;
                expect(same_output(retained[index], output_history[index]),
                       "every retained output payload and epoch survives failed attachment");
            }

            // Remove only the injected fault; retain the actual post-attempt
            // state, history, references and reset notifications for comparison.
            switch (participant)
            {
            case Participant::geometry:
                session.m_gnss.input.sample.latitude_deg = latitude;
                break;
            case Participant::covariance:
                session.m_covariance = P;
                break;
            case Participant::height:
                session.m_height_aiding = height;
                break;
            case Participant::history_epoch:
                session.m_time_us = time;
                break;
            case Participant::output_geometry:
                session.m_sensor_positions = sensors;
                break;
            }

            publish_current();
            vehicle_attitude_s after_attitude{};
            vehicle_local_position_s after_local{};
            vehicle_global_position_s after_global{};
            vehicle_odometry_s after_odometry{};
            expect(attitude_sub.copy(&after_attitude) && local_sub.copy(&after_local) &&
                       global_sub.copy(&after_global) && odometry_sub.copy(&after_odometry) &&
                       std::memcmp(&attitude, &after_attitude, (ORB_ID(vehicle_attitude))->o_size_no_padding) == 0 &&
                       std::memcmp(&local, &after_local, (ORB_ID(vehicle_local_position))->o_size_no_padding) == 0 &&
                       std::memcmp(&global, &after_global, (ORB_ID(vehicle_global_position))->o_size_no_padding) == 0 &&
                       std::memcmp(&odometry, &after_odometry, (ORB_ID(vehicle_odometry))->o_size_no_padding) == 0,
                   "failed first attachment leaks no mixed-frame output or reset notification to real uORB");
            expect(session.attach_navigation() && session.m_navigation_frame.initialized() && !session.fault(),
                   "restored participants admit a coherent first-attachment retry");

            publish_current();
            expect(local_sub.copy(&after_local) && after_local.xy_global && after_local.z_global &&
                       std::abs(after_local.z - local.z) < 1e-5f,
                   "successful retry publishes a geographic reference while preserving supported local height");
        }
    }

    static void staged_stack_budget()
    {
        // Keep the persistent module outside the worker stack, as in production.
        // This is a host execution witness under the SITL reservation, not WCET
        // or a complete analytical stack bound for another compiler/target.
        InsSessionTest test;
        for (unsigned i = 0; i < 8500; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        auto & session = test.m_filter.m_session;
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        pthread_attr_t attributes;
        if (pthread_attr_init(&attributes) != 0)
        {
            expect(false, "initialize host stack-budget test attributes");

            return;
        }

        auto const configured =
            pthread_attr_setstacksize(&attributes, formal_eskf::px4::profile::work_queue_stack_bytes);
        expect(configured == 0, "host thread accepts the actual configured SITL stack reservation");

        pthread_t worker;
        auto execute = [](void * opaque) -> void *
        {
            auto & fixture = *static_cast<InsSessionTest *>(opaque);
            for (unsigned step = 0; step < 8500; ++step)
            {
                if (step == 1500)
                {
                    // Drain queued real observations and expire their five-second
                    // support before imposing the declared numerical prior.
                    auto const R = formal_eskf::so3::to_rotation_matrix(fixture.m_filter.m_session.m_state.q_nb);
                    for (std::size_t i = 0; i < 6; ++i)
                    {
                        fixture.m_filter.m_session.m_covariance(i, i) += 2e6;
                    }

                    for (std::size_t i = 0; i < 3; ++i)
                    {
                        for (std::size_t j = 0; j < 3; ++j)
                        {
                            fixture.m_filter.m_session.m_covariance(6 + i, 6 + j) += .2 * R(2, i) * R(2, j);
                        }
                    }
                }

                if (step == 2000)
                {
                    fixture.m_send_gps = fixture.m_send_magnetic = fixture.m_send_barometer = true;
                }

                fixture.m_sample.timestamp_sample += 4000;
                fixture.tick();
            }

            return nullptr;
        };
        int started = configured;
        if (configured == 0)
        {
            started = pthread_create(&worker, &attributes, execute, &test);
        }

        pthread_attr_destroy(&attributes);
        expect(started == 0, "start bounded-stack production-module execution");

        if (started != 0)
        {
            return;
        }

        expect(pthread_join(worker, nullptr) == 0, "join completed stack-budget fixture");

        auto const & continuity = session.continuity_state();
        expect(
            !session.fault() && continuity.translation_updates >= 6 && continuity.heading_updates > 0 &&
                session.capabilities(clock_us).global_position.available,
            "actual production call chain exercises numerical sweeps and genuine recovery within the SITL reservation");

        std::printf("Staged stack fixture: %u-byte reservation; %llu translation and %llu heading guards\n",
                    unsigned(formal_eskf::px4::profile::work_queue_stack_bytes),
                    static_cast<unsigned long long>(continuity.translation_updates),
                    static_cast<unsigned long long>(continuity.heading_updates));
    }

    void warmup()
    {
        if (std::abs(m_latitude_deg) >= 84.)
        {
            // These geometric-policy fixtures supply an independently declared
            // declination. Their near-pole WMM has less than the production
            // 5-uT horizontal minimum and cannot qualify absolute heading.
            expect(m_filter.m_session.configure_magnetic({false, true, 0.2}),
                   "frame-policy fixture declares its independent heading reference");
        }

        for (unsigned i = 0; i < profile_ticks(34000); ++i)
        {
            m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            tick();
        }

        expect(m_filter.m_session.m_initialized && !m_filter.m_session.m_fault,
               "stationary real sensor sequence initializes the estimator");
        expect(m_filter.m_session.m_tilt_alignment.aligned(),
               "real gravity refinement completes tilt alignment before navigation");
        expect(m_filter.m_session.m_statistics.predictions > 0U, "post-startup ticks run prediction");
        expect(m_filter.m_session.m_gnss.corrections > 0U, "post-startup ticks run GNSS correction");

        snapshot("initialized");
    }

    void snapshot(char const * label)
    {
        if (trace_file == nullptr)
        {
            return;
        }

        std::fprintf(trace_file, "%s %llu %u %u %u %u %llu %llu %llu %llu %u %u\n", label,
                     static_cast<unsigned long long>(m_filter.m_session.m_time_us), m_filter.m_session.m_initialized,
                     m_filter.m_session.m_fault, unsigned(m_filter.m_session.m_startup.ready()),
                     unsigned(m_filter.m_session.m_tilt_alignment.aligned()),
                     static_cast<unsigned long long>(m_filter.m_session.m_statistics.predictions),
                     static_cast<unsigned long long>(m_filter.m_session.m_statistics.rejections),
                     static_cast<unsigned long long>(m_filter.m_session.m_statistics.errors),
                     static_cast<unsigned long long>(m_filter.m_session.m_statistics.gaps),
                     m_filter.m_session.m_resets.position_count, m_filter.m_session.m_resets.velocity_count);
        std::array<double, 16U + 225U> values{};
        auto const & state = m_filter.m_session.m_state;
        for (std::size_t i = 0; i < 3U; ++i)
        {
            values[i] = state.p_n(i);
            values[3U + i] = state.v_n(i);
            values[10U + i] = state.b_a(i);
            values[13U + i] = state.b_g(i);
        }

        for (std::size_t i = 0; i < 4U; ++i)
        {
            values[6U + i] = state.q_nb.coefficients()(i);
        }

        for (std::size_t row = 0; row < 15U; ++row)
        {
            for (std::size_t col = 0; col < 15U; ++col)
            {
                values[16U + 15U * row + col] = m_filter.m_session.m_covariance(row, col);
            }
        }

        trace_bytes(values.data(), sizeof(values));
        std::fprintf(trace_file, "gravity %u %u %llu %llu %llu\n",
                     unsigned(m_filter.m_session.m_tilt_alignment.aligned()),
                     unsigned(m_filter.m_session.m_gravity.active),
                     static_cast<unsigned long long>(m_filter.m_session.m_gravity.samples),
                     static_cast<unsigned long long>(m_filter.m_session.m_gravity.corrections),
                     static_cast<unsigned long long>(m_filter.m_session.m_gravity.interval_us));
        auto const & magnetic = m_filter.m_session.m_magnetic.lifecycle.state();
        auto const & heading = m_filter.m_session.m_magnetic.heading.state();
        auto const & observation = m_filter.m_session.m_magnetic.observation;
        std::fprintf(trace_file, "magnetic %u %u %u %u %u %u %u %llu %u %llu %llu %llu %llu %llu %llu\n",
                     unsigned(magnetic.active), unsigned(magnetic.action), unsigned(magnetic.stop_reason),
                     unsigned(magnetic.recovery_reason), unsigned(m_filter.m_session.m_heading_aligned),
                     unsigned(m_filter.m_session.m_resets.attitude_count), m_filter.m_session.m_resets.odometry_count,
                     static_cast<unsigned long long>(m_filter.m_session.m_magnetic.corrections),
                     unsigned(observation.fusion.decision),
                     static_cast<unsigned long long>(m_filter.m_session.m_magnetic.sample_time_us),
                     static_cast<unsigned long long>(magnetic.start_time_us),
                     static_cast<unsigned long long>(magnetic.last_fuse_time_us),
                     static_cast<unsigned long long>(magnetic.last_reset_time_us),
                     static_cast<unsigned long long>(m_filter.m_session.m_magnetic_model.lookup_count()),
                     static_cast<unsigned long long>(m_filter.m_session.m_mag_model_origin_time));
        std::array<double, 8U> magnetic_values{heading.innovation, heading.filtered_innovation,
                                               heading.horizontal_acceleration,
                                               formal_eskf::linalg::max_abs(observation.fusion.test_ratio)};
        for (std::size_t i = 0U; i < 4U; ++i)
        {
            magnetic_values[4U + i] = m_filter.m_session.m_resets.attitude_delta.coefficients()(i);
        }

        trace_bytes(magnetic_values.data(), sizeof(magnetic_values));
        auto const & gnss = m_filter.m_session.m_gnss.lifecycle.state();
        for (auto const & group : {gnss.velocity, gnss.horizontal_position})
        {
            std::fprintf(trace_file, "gnss %u %u %u %u %llu %llu %llu\n", unsigned(group.active),
                         unsigned(group.action), unsigned(group.recovery_required), unsigned(group.stop_reason),
                         static_cast<unsigned long long>(group.last_fuse_time_us),
                         static_cast<unsigned long long>(group.last_reset_time_us),
                         static_cast<unsigned long long>(group.start_time_us));
        }

        std::fprintf(trace_file, "navigation %llu %llu %u %u %u %llu %llu\n",
                     static_cast<unsigned long long>(m_filter.m_session.m_gnss.corrections),
                     static_cast<unsigned long long>(m_filter.m_session.m_statistics.baro_updates),
                     unsigned(m_filter.m_session.m_height_aiding.reference()),
                     unsigned(m_filter.m_session.m_resets.height_count),
                     unsigned(m_filter.m_session.m_resets.vertical_velocity_count),
                     static_cast<unsigned long long>(m_filter.m_session.m_gnss.sample_time_us),
                     static_cast<unsigned long long>(m_filter.m_session.m_height_aiding.progress_time()));
        std::array<double, 9U> navigation_values{
            m_filter.m_session.m_gnss.position_test_ratio,
            m_filter.m_session.m_gnss.velocity_test_ratios(0),
            m_filter.m_session.m_gnss.velocity_test_ratios(1),
            m_filter.m_session.m_gnss.velocity_test_ratios(2),
            m_filter.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).fusion.test_ratio(0),
            m_filter.m_session.m_height_aiding.session(FormalEskf::height_type::Source::gnss).fusion.test_ratio(0),
            m_filter.m_session.m_resets.height_delta,
            m_filter.m_session.m_resets.vertical_velocity_delta,
            m_filter.m_session.m_gnss.previous_altitude};
        trace_bytes(navigation_values.data(), sizeof(navigation_values));
        for (auto source : {FormalEskf::height_type::Source::barometer, FormalEskf::height_type::Source::gnss})
        {
            auto const & aid = m_filter.m_session.m_height_aiding.session(source);
            std::fprintf(
                trace_file, "height %u %u %u %u %u %u %llu %llu %llu %llu\n", unsigned(aid.active), unsigned(aid.fault),
                unsigned(aid.fusion_reset), unsigned(aid.stop_reason), aid.device_id, unsigned(aid.calibration_count),
                static_cast<unsigned long long>(aid.sample_time), static_cast<unsigned long long>(aid.data_time),
                static_cast<unsigned long long>(aid.progress_time), static_cast<unsigned long long>(aid.fused_time));
            std::array<double, 9U> height_values{
                aid.bias.value,        aid.bias.variance,      aid.bias.maximum_variance,
                aid.bias.signed_ratio, aid.bias.positive_time, aid.bias.negative_time,
                aid.bias.dt,           aid.fusion_innovation,  aid.fusion.test_ratio(0)};
            trace_bytes(height_values.data(), sizeof(height_values));
        }
    }

    // Direct owner fixtures have no delayed queue: supply their explicit zero-delay receipt schedule.
    // Production Run scenarios obtain this fact from the real ObservationHistory instead.
    formal_eskf::runtime::ObservationReceipt navigation_receipt() const
    {
        auto const latest = m_filter.m_session.m_time_us;
        return {latest, std::min(latest, m_filter.m_baro.timestamp_sample), m_filter.m_session.m_barometer.generation};
    }

    void select_navigation_inputs()
    {
        auto & f = m_filter;
        f.m_session.m_gnss.input = {f.m_gps.timestamp_sample, 0, 0, 0, FormalEskf::decode_gnss(f.m_gps)};
        // Direct owner cases below intentionally exercise a raw receiver binding.
        f.m_session.m_gnss.input.sample.stamp.source.logical_stream_id = 0;
        // These owner tests inject quality decisions downstream of pair screening.
        // Supply the corresponding admitted pair once, including for quality loss.
        auto const & gps = f.m_session.m_gnss.input.sample;
        if (f.m_session.m_gnss.sample.time_us != 0 && std::isfinite(gps.latitude_deg) &&
            gps.stamp.time_us > f.m_session.m_height_datum.time_us())
        {
            expect(f.m_session.update_height_datum(gps.stamp.time_us,
                                                   {gps.latitude_deg, gps.longitude_deg, gps.altitude_ellipsoid_m},
                                                   gps.altitude_msl_m),
                   "provide the paired heights for this selected observation");
        }
        f.m_session.m_context = {f.land_state(), f.vehicle_state()};
        f.m_session.m_gnss.context = f.m_session.startup_context(f.m_session.m_gnss.input.time_us, 3000000U);
        f.m_session.m_barometer = {f.m_baro.timestamp_sample, 0, 0, 0, FormalEskf::decode_barometer(f.m_baro)};
    }

    void prepare_navigation()
    {
        auto & f = m_filter;
        f.m_session.m_initialized = true;
        f.m_session.m_msl_initialized = true;
        f.m_session.m_heading_aligned = true;
        // Isolated navigation-owner fixture supplies completed tilt explicitly;
        // public Run startup is exercised independently.
        expect(formal_eskf::succeeded(f.m_session.m_tilt_alignment.update({}, FormalEskf::matrix3_type{})),
               "navigation-owner fixture has aligned tilt");

        f.m_session.m_time_us = clock_us;
        f.m_session.m_covariance = FormalEskf::covariance_type::identity();
        f.m_session.m_origin.projection.set_origin(47.397742, 8.545594, clock_us);
        f.m_session.m_origin.time_us = clock_us;
        f.m_session.m_origin.altitude_msl_m = 488.;
        expect(formal_eskf::succeeded(f.m_session.m_navigation_frame.initialize({47.397742, 8.545594, 535.})) &&
                   f.m_session.update_height_datum(clock_us, {47.397742, 8.545594, 535.}, 488.),
               "prepare geometric frame and paired height datum");

        f.m_gps.device_id = 201U;
        f.m_gps.latitude_deg = 47.397742;
        f.m_gps.longitude_deg = 8.545594;
        f.m_gps.altitude_msl_m = 488.;
        f.m_gps.altitude_ellipsoid_m = 535.;
        f.m_gps.fix_type = 3U;
        f.m_gps.satellites_used = 12U;
        f.m_gps.hdop = 0.7f;
        f.m_gps.vdop = 0.9f;
        f.m_gps.eph = 0.7f;
        f.m_gps.epv = 1.f;
        f.m_gps.s_variance_m_s = 0.2f;
        f.m_gps.vel_ned_valid = true;
        f.m_session.m_gnss.metadata_valid = true;
        f.m_session.m_gnss.quality_result.decision = formal_eskf::runtime::GnssQualityDecision::accepted;
        f.m_baro.baro_device_id = 401U;
        f.m_baro.baro_alt_meter = 538.f;
        expect(formal_eskf::succeeded(f.m_session.m_height_aiding.initialize(clock_us, 488.)),
               "initialize height datum");
    }

    void navigation_tick(bool gnss = true, bool barometer = true, std::uint64_t dt = 20000U)
    {
        auto & f = m_filter;
        clock_us += dt;
        f.m_session.m_time_us = clock_us;
        f.m_session.m_gnss.sample = {};
        if (gnss)
        {
            f.m_gps.timestamp_sample = clock_us;
            f.m_session.m_gnss.sample = {clock_us, f.m_session.m_gnss.quality_result.decision};
        }

        if (barometer)
        {
            f.m_baro.timestamp_sample = clock_us;
        }

        select_navigation_inputs();
        f.m_session.fuse_gps({});
        f.update_innovations();
        if (!f.m_session.m_fault)
        {
            select_navigation_inputs();
            f.m_session.fuse_height(navigation_receipt());
            f.update_innovations();
        }

        f.publish(FormalEskf::imu_type{});
        f.publish_status(clock_us);
        capture_outputs();
        snapshot("navigation");
    }

    void start_navigation()
    {
        prepare_navigation();
        auto const samples = m_filter.m_session.m_height_aiding.barometer_warmup_samples() + 3U;
        for (unsigned i = 0U; i < samples; ++i)
        {
            navigation_tick();
        }

        expect(!m_filter.m_session.m_fault &&
                   m_filter.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).active,
               "two-source navigation startup");
    }

    static void navigation_fusion(bool inhibit)
    {
        InsSessionTest test;
        test.prepare_navigation();
        test.navigation_tick();
        auto & f = test.m_filter;
        expect(f.m_session.m_resets.position_count == 1U && f.m_session.m_resets.velocity_count == 1U &&
                   f.m_session.m_resets.height_count == 1U && f.m_session.m_gnss.corrections == 0U,
               "first qualified sample resets three groups without counting correction");

        f.m_session.m_covariance = FormalEskf::covariance_type::identity();
        f.m_session.m_covariance(3, 9) = f.m_session.m_covariance(9, 3) = 0.2;
        f.m_session.m_covariance(0, 12) = f.m_session.m_covariance(12, 0) = 0.2;
        f.m_gps.vel_n_m_s = 1.f;
        f.m_gps.latitude_deg += 0.000005;
        f.m_session.m_bias_learning_result.bias_update = {{!inhibit, !inhibit, !inhibit},
                                                          {!inhibit, !inhibit, !inhibit}};
        test.navigation_tick();
        expect(!f.m_session.m_fault && f.m_session.m_gnss.corrections == 3U && f.m_session.m_state.v_n(0) > 0.,
               "velocity then position then height each count a correction");
        expect((f.m_session.m_state.b_a(0) == 0.) == inhibit && (f.m_session.m_state.b_g(0) == 0.) == inhibit,
               "permissions reach velocity and horizontal gain rows");

        auto const position_progress = f.m_session.m_gnss.lifecycle.state().horizontal_position.last_fuse_time_us;
        f.m_gps.latitude_deg += 1.;
        f.m_gps.vel_n_m_s = 1.1f;
        test.navigation_tick();
        expect(!f.m_session.m_fault && f.m_session.m_gnss.lifecycle.state().velocity.last_fuse_time_us == clock_us &&
                   f.m_session.m_gnss.lifecycle.state().horizontal_position.last_fuse_time_us == position_progress,
               "position rejection does not undo successful velocity fusion");
    }

    enum class GnssInputCase
    {
        duplicate,
        future,
        stale,
        velocity_invalid,
        metadata_invalid,
        receiver,
        quality
    };

    static void navigation_admission(GnssInputCase scenario)
    {
        InsSessionTest test;
        test.prepare_navigation();
        auto & f = test.m_filter;
        f.m_land.timestamp = clock_us;
        f.m_land.landed = true;
        f.m_land.at_rest = true;
        for (unsigned i = 0U; i < 502U; ++i)
        {
            clock_us += 20000U;
            f.m_session.m_time_us = clock_us;
            f.m_gps.timestamp_sample = clock_us;
            f.m_land.timestamp = clock_us;
            test.select_navigation_inputs();
            f.m_session.update_gps_quality();
            f.update_innovations();
        }

        expect(f.m_session.gps_good(), "real monitor qualifies after ten seconds");

        auto const seen = f.m_session.m_gnss.sample_time_us;
        auto const previous = f.m_session.m_gnss.previous_fix.time_us();
        clock_us += 600000U;
        f.m_session.m_time_us = clock_us;
        f.m_gps.timestamp_sample = clock_us;
        switch (scenario)
        {
        case GnssInputCase::duplicate:
            f.m_gps.timestamp_sample = seen;
            break;
        case GnssInputCase::future:
            f.m_gps.timestamp_sample = clock_us + 1U;
            break;
        case GnssInputCase::stale:
            f.m_gps.timestamp_sample = clock_us - 500001U;
            break;
        case GnssInputCase::velocity_invalid:
            f.m_gps.vel_ned_valid = false;
            break;
        case GnssInputCase::metadata_invalid:
            f.m_gps.latitude_deg = std::numeric_limits<double>::quiet_NaN();
            break;
        case GnssInputCase::receiver:
            ++f.m_gps.device_id;
            break;
        case GnssInputCase::quality:
            f.m_gps.satellites_used = 1U;
            break;
        }

        test.select_navigation_inputs();
        f.m_session.update_gps_quality();
        f.update_innovations();
        bool const ignored = scenario == GnssInputCase::duplicate || scenario == GnssInputCase::future ||
                             scenario == GnssInputCase::stale || scenario == GnssInputCase::velocity_invalid;
        expect((f.m_session.m_gnss.sample.time_us == 0U) == ignored && !f.m_session.m_fault,
               "admission precedes qualification");

        if (ignored)
        {
            expect(f.m_session.m_gnss.previous_fix.time_us() == previous,
                   "ignored arrival does not advance drift reference");
        }

        if (scenario == GnssInputCase::metadata_invalid)
        {
            expect(!f.m_session.m_gnss.metadata_valid && !f.m_session.m_gnss.sample.quality_available &&
                       f.m_session.m_statistics.rejections == 1U,
                   "malformed coordinates revoke metadata, not a bad-fix substitute");
        }

        if (scenario == GnssInputCase::receiver || scenario == GnssInputCase::quality)
        {
            expect(!f.m_session.gps_good(), "changed receiver and failed checks cannot retain qualification");
        }

        if (scenario == GnssInputCase::receiver)
        {
            expect(f.m_position_ratios[0].time_us == 0 && f.m_velocity_ratios[0].time_us == 0 &&
                       std::isnan(f.m_velocity_ratios[0].filtered),
                   "receiver replacement clears innovation reporting history before requalification");
        }

        test.snapshot("GNSS-admission");
    }

    static void navigation_outage()
    {
        InsSessionTest test;
        test.start_navigation();
        auto & f = test.m_filter;
        auto const resets = f.m_session.m_resets.height_count;
        test.navigation_tick(false, true, 999999U);
        expect(f.m_session.m_height_aiding.reference() == FormalEskf::height_type::Source::gnss, "height data grace");

        test.navigation_tick(false, true, 1U);
        expect(f.m_session.m_height_aiding.reference() == FormalEskf::height_type::Source::barometer &&
                   f.m_session.m_resets.height_count == resets,
               "fallback switches reference without reset");

        test.navigation_tick(false, true, 6000001U);
        expect(!f.m_session.m_gnss.lifecycle.state().velocity.active &&
                   !f.m_session.gps_velocity_valid(formal_eskf::px4::profile::gnss::maximum_aiding_age_us),
               "seven-second GNSS stop");

        f.m_gps.altitude_ellipsoid_m += 5.;
        f.m_gps.altitude_msl_m += 5.;
        test.navigation_tick();
        expect(!f.m_session.m_fault && f.m_session.m_resets.height_count == std::uint8_t(resets + 1U) &&
                   f.m_session.m_height_aiding.reference() == FormalEskf::height_type::Source::gnss,
               "returning qualified GNSS reclaims height with real reset");
    }

    static void navigation_failure(bool reset)
    {
        InsSessionTest test;
        test.prepare_navigation();
        if (!reset)
        {
            test.navigation_tick();
        }

        auto & f = test.m_filter;
        auto const velocity_resets = f.m_session.m_resets.velocity_count;
        auto const position_resets = f.m_session.m_resets.position_count;
        auto const corrections = f.m_session.m_gnss.corrections;
        // Both receiver velocity and position need the declared geographic frame.
        // Malformed coordinates cannot be used to interpret even a finite velocity.
        f.m_gps.latitude_deg = std::numeric_limits<double>::quiet_NaN();
        f.m_gps.vel_n_m_s = 1.f;
        auto const prior = f.m_session.m_state;
        test.navigation_tick();
        expect(f.m_session.m_fault && f.m_session.m_statistics.errors == 1U &&
                   f.m_session.m_state.v_n(0) == prior.v_n(0),
               "malformed receiver frame faults before numerical fusion");
        expect(f.m_session.m_resets.position_count == position_resets &&
                   f.m_session.m_resets.velocity_count == velocity_resets &&
                   f.m_session.m_gnss.corrections == corrections,
               "invalid receiver frame cannot advance either group's bookkeeping");
    }

    enum class HeightInputCase
    {
        duplicate,
        future,
        stale,
        invalid,
        calibration,
        unqualified
    };

    static void height_admission(HeightInputCase scenario)
    {
        InsSessionTest test;
        test.start_navigation();
        auto & f = test.m_filter;
        auto const progress = f.m_session.m_height_aiding.progress_time();
        auto const sample_time =
            f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).sample_time;
        clock_us += scenario == HeightInputCase::stale ? 220000U : 20000U;
        f.m_session.m_time_us = clock_us;
        f.m_session.m_gnss.sample = {};
        f.m_baro.timestamp_sample = clock_us;
        switch (scenario)
        {
        case HeightInputCase::duplicate:
            f.m_baro.timestamp_sample = sample_time;
            break;
        case HeightInputCase::future:
            f.m_baro.timestamp_sample = clock_us + 1U;
            break;
        case HeightInputCase::stale:
            f.m_baro.timestamp_sample = clock_us - 200000U;
            break;
        case HeightInputCase::invalid:
            f.m_baro.baro_alt_meter = std::numeric_limits<float>::quiet_NaN();
            break;
        case HeightInputCase::calibration:
            ++f.m_baro.calibration_count;
            break;
        case HeightInputCase::unqualified:
            f.m_session.m_gnss.sample = {clock_us, formal_eskf::runtime::GnssQualityDecision::rejected};
            f.m_session.m_gnss.quality_result.decision = formal_eskf::runtime::GnssQualityDecision::rejected;
            f.m_gps.timestamp_sample = clock_us;
            break;
        }

        test.select_navigation_inputs();
        f.m_session.fuse_height(test.navigation_receipt());
        f.update_innovations();
        expect(!f.m_session.m_fault, "height admission rejection is not an estimator fault");

        if (scenario != HeightInputCase::unqualified)
        {
            expect(f.m_session.m_height_aiding.progress_time() == progress,
                   "invalid/unready source cannot report progress");
        }
        else
        {
            expect(!f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::gnss).active,
                   "unqualified GNSS cannot claim height fusion");
        }

        if (scenario == HeightInputCase::calibration)
        {
            expect(f.m_height_ratios[0].time_us == 0,
                   "barometer calibration clears diagnostic filtering with its bias history");
        }

        test.snapshot("height-admission");
    }

    static void height_transaction_failure()
    {
        InsSessionTest test;
        test.start_navigation();
        auto & f = test.m_filter;
        auto const prior = f.m_session.m_state;
        auto const covariance = f.m_session.m_covariance;
        auto const progress = f.m_session.m_height_aiding.progress_time();
        auto const bias = f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).bias.value;
        auto const resets = f.m_session.m_resets.height_count;
        clock_us += 20000U;
        f.m_session.m_time_us = clock_us;
        f.m_session.m_gnss.sample = {clock_us, formal_eskf::runtime::GnssQualityDecision::accepted};
        f.m_gps.timestamp_sample = clock_us;
        f.m_baro.timestamp_sample = clock_us;
        f.m_baro.baro_alt_meter += 1.f;
        // Invalid covariance fails the first numerical operation but must also roll
        // back the preceding tentative bias update and all source watermarks.
        f.m_session.m_covariance(0, 0) = std::numeric_limits<double>::quiet_NaN();
        test.select_navigation_inputs();
        f.m_session.fuse_height(test.navigation_receipt());
        f.update_innovations();
        expect(f.m_session.m_fault && f.m_session.m_statistics.errors == 1U &&
                   f.m_session.m_height_aiding.progress_time() == progress &&
                   f.m_session.m_resets.height_count == resets &&
                   f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).bias.value == bias &&
                   formal_eskf::linalg::max_abs(f.m_session.m_state.p_n - prior.p_n) == 0. &&
                   f.m_session.m_covariance(2, 2) == covariance(2, 2),
               "failed height transaction leaves estimator/history intact");

        test.snapshot("height-rollback");
    }

    static void height_output_failure()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        // Isolated caller composition: retain real seeded histories, but supply
        // quality outcomes directly to exercise the failure between two owners.
        session.m_gnss.quality_result.decision = formal_eskf::runtime::GnssQualityDecision::rejected;
        test.navigation_tick();
        expect(!session.height_aiding().session(FormalEskf::height_type::Source::gnss).active,
               "stop height source before testing its real reset");

        clock_us += 20000;
        session.m_time_us = clock_us;
        session.m_gnss.sample = {clock_us, formal_eskf::runtime::GnssQualityDecision::accepted};
        session.m_gnss.quality_result.decision = formal_eskf::runtime::GnssQualityDecision::accepted;
        f.m_gps.timestamp_sample = f.m_baro.timestamp_sample = clock_us;
        f.m_gps.vel_n_m_s = .01f;
        f.m_gps.altitude_ellipsoid_m += 3.;
        f.m_gps.altitude_msl_m += 3.;
        test.select_navigation_inputs();
        auto const preceding_velocity = session.state().v_n;
        session.fuse_gps({});
        using Group = FormalEskf::session_type::Group;
        auto const corrections = session.m_gnss.corrections;
        expect(!session.fault() &&
                   session.report(Group::gnss_velocity).outcome ==
                       formal_eskf::runtime::FusionDiagnostic::Outcome::corrected &&
                   session.state().v_n(0) != preceding_velocity(0),
               "the preceding real velocity correction commits before the failing height transaction");

        auto const output = session.m_output.current();
        auto const prior = session.state();
        auto const covariance = session.covariance();
        auto const progress = session.height_aiding().progress_time();
        auto const reference = session.height_aiding().reference();
        auto const diagnostic_time = f.m_height_ratios[1].time_us;
        auto const resets = session.resets().height_count;
        auto const published = f.m_last_output;
        // The public output owner latches a numerical fault without modifying
        // its history; the session discovers it at the next reset dependency.
        expect(!session.m_output.apply_reset({}, {}, FormalEskf::vector3(NAN, 0., 0.)),
               "inject a failed output participant through its checked operation");

        session.fuse_height(test.navigation_receipt());
        auto const event = session.m_innovations.height[1];
        f.update_innovations();
        expect(session.fault() && !event.reset && session.height_aiding().progress_time() == progress &&
                   session.height_aiding().reference() == reference &&
                   formal_eskf::linalg::max_abs(session.state().p_n - prior.p_n) == 0 &&
                   formal_eskf::linalg::max_abs(session.state().v_n - prior.v_n) == 0 &&
                   session.m_gnss.corrections == corrections &&
                   formal_eskf::linalg::max_abs(session.covariance() - covariance) == 0,
               "staged height recovery commits neither main state nor owner when output preparation fails");
        expect(session.resets().height_count == resets && f.m_last_output == published &&
                   formal_eskf::linalg::max_abs(session.m_output.current().p_n - output.p_n) == 0 &&
                   session.m_output.current().time_us == output.time_us && !session.output_validity(clock_us).healthy,
               "failed output dependency preserves its history/counters and withdraws usable output");
        expect(f.m_height_ratios[1].time_us == diagnostic_time,
               "failed staged recovery cannot publish a successful reset diagnostic");

        auto const repeated = session.take_innovations();
        expect(!repeated.height[1].reset && !repeated.height[1].measurement,
               "failed recovery does not leave a consumable success event");
    }

    static void navigation_rejected_quality()
    {
        InsSessionTest test;
        test.start_navigation();
        auto & f = test.m_filter;
        auto const progress = f.m_session.m_gnss.lifecycle.state().velocity.last_fuse_time_us;
        auto const corrections = f.m_session.m_gnss.corrections;
        f.m_session.m_gnss.quality_result.decision = formal_eskf::runtime::GnssQualityDecision::rejected;
        f.m_gps.vel_d_m_s = 1.f;
        test.navigation_tick();
        expect(!f.m_session.m_fault && f.m_session.m_gnss.vertical_innovation.active &&
                   f.m_session.m_gnss.vertical_innovation.innovation < 0. &&
                   formal_eskf::linalg::dot(f.m_session.m_gnss.velocity_test_ratios,
                                            f.m_session.m_gnss.velocity_test_ratios) > 0. &&
                   f.m_session.m_gnss.lifecycle.state().velocity.last_fuse_time_us == progress &&
                   f.m_session.m_gnss.corrections == corrections,
               "active rejected-quality source supplies health evidence without fusion");

        f.m_session.m_gnss.metadata_valid = false;
        test.navigation_tick();
        expect(!f.m_session.m_gnss.vertical_innovation.active, "invalid metadata clears velocity evidence");
    }

    static void navigation_timeout()
    {
        InsSessionTest test;
        test.start_navigation();
        auto & f = test.m_filter;
        auto const position_resets = f.m_session.m_resets.position_count;
        auto const velocity_resets = f.m_session.m_resets.velocity_count;
        f.m_gps.vel_n_m_s = 100.f;
        f.m_gps.latitude_deg += 0.01;
        for (unsigned i = 0U; i < 350U; ++i)
        {
            test.navigation_tick();
        }

        expect(f.m_session.m_gnss.position_rejected && f.m_session.m_gnss.velocity_rejected,
               "rejected production navigation records actual decisions");
        expect(f.m_session.m_resets.position_count == position_resets &&
                   f.m_session.m_resets.velocity_count == velocity_resets,
               "coupled timeout is strict at seven seconds");

        test.navigation_tick();
        expect(!f.m_session.m_fault && f.m_session.m_resets.position_count == position_resets + 1U &&
                   f.m_session.m_resets.velocity_count == velocity_resets + 1U,
               "both horizontal decisions survive velocity-first reset feedback");
        expect(!f.m_session.m_gnss.position_rejected && !f.m_session.m_gnss.velocity_rejected,
               "successful resets clear prior navigation rejection diagnostics");
        expect(f.m_position_ratios[0].filtered == 0. && f.m_velocity_ratios[2].filtered == 0. &&
                   f.m_velocity_ratios[2].time_us == f.m_session.m_gnss.sample.time_us,
               "navigation resets zero filtered innovation at the reset observation epoch");
    }

    static void height_combined_resets()
    {
        InsSessionTest test;
        test.start_navigation();
        auto & f = test.m_filter;
        f.m_session.m_gnss.quality_result.decision = formal_eskf::runtime::GnssQualityDecision::rejected;
        test.navigation_tick();
        f.m_baro.baro_alt_meter += 1000.f;
        for (unsigned i = 0U; i < 250U; ++i)
        {
            test.navigation_tick(false);
        }

        auto const position = f.m_session.m_state.p_n(2);
        auto const height_resets = f.m_session.m_resets.height_count;
        auto const vertical_resets = f.m_session.m_resets.vertical_velocity_count;
        f.m_gps.altitude_ellipsoid_m += 3.;
        f.m_gps.altitude_msl_m += 3.;
        f.m_session.m_gnss.quality_result.decision = formal_eskf::runtime::GnssQualityDecision::accepted;
        test.navigation_tick();
        expect(!f.m_session.m_fault && f.m_session.m_resets.height_count == std::uint8_t(height_resets + 2U) &&
                   std::abs(f.m_session.m_resets.height_delta - (-3. - position)) < 2e-7 &&
                   f.m_session.m_resets.vertical_velocity_count == std::uint8_t(vertical_resets + 1U),
               "pre-height Down reset and two height resets retain distinct counters and aggregate height delta");
    }

    static void navigation_context(bool fresh_land, bool armed)
    {
        InsSessionTest test;
        test.prepare_navigation();
        auto & f = test.m_filter;
        f.m_vehicle_status.timestamp = clock_us;
        f.m_vehicle_status.arming_state =
            armed ? vehicle_status_s::ARMING_STATE_ARMED : vehicle_status_s::ARMING_STATE_DISARMED;
        f.m_land.timestamp = fresh_land ? clock_us : clock_us - 3000000U;
        f.m_land.landed = true;
        f.m_land.at_rest = true;
        f.m_gps.vel_n_m_s = 10.f;
        f.m_gps.timestamp_sample = clock_us;
        test.select_navigation_inputs();
        f.m_session.update_gps_quality();
        f.update_innovations();
        // Ground/rest checks reject velocity; fresh land overrides armed state.
        expect(!f.m_session.m_fault && f.m_session.m_gnss.quality_result.failures.horizontal_speed == fresh_land,
               "fresh land context overrides arming; exactly three-second-old land is unavailable");

        test.snapshot("GNSS-context");
    }

    static void output_mapping(bool stale, bool fault)
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto const expected_position = FormalEskf::vector3(1.23456789, -2.34567891, -3.45678912);
        auto const expected_velocity = FormalEskf::vector3(4., 5., 6.);
        expect(f.m_session.reset_output({}, expected_velocity - f.m_session.m_output.current().v_n,
                                        expected_position - f.m_session.m_output.current().p_n),
               "set distinct current output for mapping");

        f.m_session.m_state.p_n = FormalEskf::vector3(100., 200., 300.);
        f.m_session.m_state.v_n = FormalEskf::vector3(-4., -5., -6.);
        f.m_session.m_state.b_a = FormalEskf::vector3(0.01, 0.02, 0.03);
        f.m_session.m_state.b_g = FormalEskf::vector3(0.04, 0.05, 0.06);
        f.m_session.m_resets.position_delta = FormalEskf::vector2_type::from_row_major({0.1, 0.2});
        f.m_session.m_resets.velocity_delta = FormalEskf::vector3(0.3, 0.4, 0.5);
        f.m_session.m_resets.height_delta = -0.6;
        f.m_session.m_resets.vertical_velocity_delta = 0.7;
        f.m_session.m_resets.position_count = 253U;
        f.m_session.m_resets.height_count = 254U;
        f.m_session.m_resets.velocity_count = 255U;
        f.m_session.m_resets.vertical_velocity_count = 252U;
        f.m_session.m_resets.odometry_count = 251U;
        f.m_session.m_fault = fault;
        f.m_last_output = f.m_session.m_output.current().time_us - 10000U;
        if (stale)
        {
            clock_us += 100000U;
        }

        FormalEskf::imu_type imu{FormalEskf::vector3(0.1, 0.2, -9.7), FormalEskf::vector3(0.4, 0.5, 0.6)};
        f.publish(imu);
        f.publish_status(clock_us);
        estimator_status_s status{};
        estimator_status_flags_s flags{};
        estimator_sensor_bias_s bias{};
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &bias);
        expect(status.timestamp == clock_us && status.timestamp_sample == f.m_session.m_time_us &&
                   bias.timestamp_sample == f.m_session.m_time_us && flags.timestamp_sample == f.m_session.m_time_us &&
                   bool(status.solution_status_flags & 1U) == (!stale && !fault) &&
                   bias.accel_bias_valid == (!stale && !fault),
               "status/bias keep the delayed epoch and revoke validity at wall-age/fault boundary");
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            expect(bias.accel_bias[axis] == float(f.m_session.m_state.b_a(axis)) &&
                       bias.gyro_bias[axis] == float(f.m_session.m_state.b_g(axis)) &&
                       bias.accel_bias_variance[axis] == float(f.m_session.m_covariance(9 + axis, 9 + axis)) &&
                       bias.gyro_bias_variance[axis] == float(f.m_session.m_covariance(12 + axis, 12 + axis)),
                   "bias values and variances are the same delayed prior as their sample timestamp");
        }
        expect(status.reset_count_pod_d == 254U && status.reset_count_vel_d == 252U &&
                   flags.cs_inertial_dead_reckoning == (stale || fault),
               "status reset and validity mapping");

        bool updated{};
        orb_check(test.m_outputs[1], &updated);
        expect(updated == (!stale && !fault), "stale or faulted output cannot publish navigation");

        if (updated)
        {
            vehicle_local_position_s local{};
            vehicle_global_position_s global{};
            vehicle_odometry_s odometry{};
            orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
            orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
            orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
            auto const output = f.m_session.body_output();
            expect(local.x == float(output.position_n(0)) && local.vx == float(output.velocity_n(0)) &&
                       local.delta_z == float(-0.6) && global.delta_alt == -local.delta_z &&
                       local.z_reset_counter == global.alt_reset_counter && odometry.reset_counter == 251U &&
                       odometry.q[0] == float(output.q_nb.coefficients()(0)),
                   "navigation reads current output, with reset signs/counters and published rounding");

            double latitude{}, longitude{};
            MapProjection{f.m_session.m_origin.projection.latitude_deg(),
                          f.m_session.m_origin.projection.longitude_deg()}
                .reproject(local.x, local.y, latitude, longitude);
            expect(std::abs(global.lat - latitude) < 1e-9 && std::abs(global.lon - longitude) < 1e-9 &&
                       local.xy_valid && local.z_valid && global.alt == float(output.altitude_msl_m),
                   "fixed projection and exact geographic output describe the current body point");
            expect(local.timestamp_sample == f.m_session.m_output.current().time_us &&
                       global.timestamp_sample == local.timestamp_sample &&
                       odometry.timestamp_sample == local.timestamp_sample &&
                       local.timestamp_sample - status.timestamp_sample == 212000U &&
                       local.heading_var == float(f.m_session.rotation_variance_n()(2)),
                   "current navigation and delayed covariance proxy have explicitly different epochs");
        }

        test.capture_outputs();
        test.snapshot("output-mapping");
    }

    static void output_cadence()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        f.m_last_output = clock_us;
        f.m_last_status = clock_us;
        auto const last = f.m_last_output;
        for (unsigned tick = 1; tick <= 3; ++tick)
        {
            auto const count = publications;
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
            expect(publications == count + (tick == 3 ? 4U : 1U),
                   "attitude publishes every real interval; navigation only when ten milliseconds elapsed");
            expect(f.m_last_output == (tick == 3 ? clock_us : last),
                   "250 Hz input realizes the navigation limit at twelve milliseconds");
        }

        f.m_session.m_initialized = false;
        f.publish_status(clock_us);
        bool updated{};
        orb_check(test.m_outputs[6], &updated);
        expect(!updated, "uninitialized status does not publish bias estimates");

        test.capture_outputs();
        test.snapshot("output-cadence");
    }

    static void check_initial_outputs(std::array<int, 7> const & outputs)
    {
        vehicle_attitude_s attitude{};
        vehicle_local_position_s local{};
        vehicle_global_position_s global{};
        vehicle_odometry_s odometry{};
        estimator_status_s status{};
        estimator_status_flags_s flags{};
        estimator_sensor_bias_s bias{};
        expect(orb_copy(ORB_ID(vehicle_attitude), outputs[0], &attitude) == 0 &&
                   orb_copy(ORB_ID(vehicle_local_position), outputs[1], &local) == 0 &&
                   orb_copy(ORB_ID(vehicle_global_position), outputs[2], &global) == 0 &&
                   orb_copy(ORB_ID(vehicle_odometry), outputs[3], &odometry) == 0 &&
                   orb_copy(ORB_ID(estimator_status), outputs[4], &status) == 0 &&
                   orb_copy(ORB_ID(estimator_status_flags), outputs[5], &flags) == 0 &&
                   orb_copy(ORB_ID(estimator_sensor_bias), outputs[6], &bias) == 0,
               "startup prepares actual storage for all seven topics");
        expect(attitude.timestamp == 0U && attitude.timestamp_sample == 0U && std::isnan(attitude.q[0]) &&
                   local.timestamp == 0U && !local.xy_valid && !local.z_valid && !local.v_xy_valid &&
                   !local.v_z_valid && global.timestamp == 0U && !global.lat_lon_valid && !global.alt_valid &&
                   odometry.timestamp == 0U && odometry.quality == 0 && std::isnan(odometry.q[0]) &&
                   status.timestamp == 0U && status.solution_status_flags == 0U && flags.timestamp == 0U &&
                   !flags.cs_tilt_align && !flags.cs_yaw_align && bias.timestamp == 0U && !bias.accel_bias_valid &&
                   !bias.gyro_bias_valid,
               "preparation marks no estimate, never a fabricated valid sample");
    }

    static void publication_preparation()
    {
        InsSessionTest test;
        check_initial_outputs(test.m_outputs);
        test.warmup();
        auto & f = test.m_filter;
        f.m_last_output = clock_us - 10000U;
        auto const state = f.m_session.m_state;
        dependency_failures.publication = ORB_ID(vehicle_attitude);
        f.publish_attitude(clock_us);
        dependency_failures.publication = nullptr;
        expect(f.m_publication_failures == 1U && !f.m_session.m_fault && same_bits(state.p_n, f.m_session.m_state.p_n),
               "publication error is counted without pretending estimator failure or delivery success");

        f.update_diagnostics(clock_us);
        FormalEskf::Diagnostics view;
        expect(f.read_diagnostics(view) && view.publication_failures == 1U,
               "publication failure reaches shell snapshot");
    }

    // Pinned uORB layouts put delivery and sample epochs first. Keep this explicit
    // rather than interpreting arbitrary messages through a surrogate wire type.
    using TopicBytes = std::array<unsigned char, 512>;
    using OutputMessages = std::array<TopicBytes, 7>;

    OutputMessages read_outputs() const
    {
        OutputMessages result{};
        for (std::size_t i = 0; i < m_topics.size(); ++i)
        {
            if (m_topics[i]->o_size > result[i].size())
            {
                expect(false, "output fits capture storage");
                continue;
            }
            expect(orb_copy(m_topics[i], m_outputs[i], result[i].data()) == 0, "read retained output");
        }
        return result;
    }

    static std::uint64_t output_epoch(TopicBytes const & message, bool sample = false)
    {
        auto const layout = []<typename Message>()
        {
            static_assert(offsetof(Message, timestamp) == 0);
            static_assert(offsetof(Message, timestamp_sample) == sizeof(std::uint64_t));
        };
        layout.operator()<vehicle_attitude_s>();
        layout.operator()<vehicle_local_position_s>();
        layout.operator()<vehicle_global_position_s>();
        layout.operator()<vehicle_odometry_s>();
        layout.operator()<estimator_status_s>();
        layout.operator()<estimator_status_flags_s>();
        layout.operator()<estimator_sensor_bias_s>();
        std::uint64_t result{};
        std::memcpy(&result, message.data() + (sample ? sizeof(result) : 0), sizeof(result));
        return result;
    }

    static void output_delivery(orb_id_t failed_topic)
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        auto const before = test.read_outputs();
        auto const predictions = session.statistics().predictions;
        auto const delayed = session.fusion_time_us();
        auto const old_current = session.output_predictor().current();
        auto const errors = f.m_publication_failures;
        expect(session.output_validity(clock_us).navigation && session.heading_aligned(),
               "all seven established output producers are admitted before delivery failure");

        f.m_last_output = old_current.time_us - 10000;
        f.m_last_status = clock_us - 100000;
        test.m_sample.delta_velocity[0] = .01f;
        dependency_failures.publication = failed_topic;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        dependency_failures.publication = nullptr;
        auto const after = test.read_outputs();
        for (std::size_t i = 0; i < test.m_topics.size(); ++i)
        {
            if (test.m_topics[i] == failed_topic)
            {
                expect(before[i] == after[i], "failed topic retains its old payload and epochs");
            }
            else
            {
                expect(output_epoch(after[i]) == clock_us && output_epoch(before[i]) < clock_us,
                       "independent successful topics deliver despite another topic's error");
                expect(output_epoch(after[i], true) ==
                           (i < 4 ? session.output_predictor().current().time_us : session.fusion_time_us()),
                       "each successful topic preserves its current or delayed sample epoch");
            }
        }
        expect(f.m_publication_failures == errors + 1 && !session.fault() &&
                   session.statistics().predictions == predictions + 1 && session.fusion_time_us() == delayed + 4000 &&
                   session.output_predictor().current().time_us == old_current.time_us + 4000 &&
                   !same_bits(old_current.v_n, session.output_predictor().current().v_n),
               "delivery failure neither rolls back a real prediction nor becomes an estimator fault");
        FormalEskf::Diagnostics view;
        expect(f.read_diagnostics(view) && view.publication_failures == errors + 1,
               "delivery error remains visible in the diagnostic snapshot");

        f.m_last_output -= 10000;
        f.m_last_status -= 100000;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        auto const recovered = test.read_outputs();
        for (auto const & message : recovered)
        {
            expect(output_epoch(message) == clock_us, "next due publication recovers without restarting estimation");
        }
        expect(f.m_publication_failures == errors + 1, "successful recovery does not erase or repeat the error");
    }

    static void output_no_subscribers()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto const errors = f.m_publication_failures;
        for (int & subscription : test.m_outputs)
        {
            expect(orb_unsubscribe(subscription) == 0, "remove ordinary output subscriber");
            subscription = -1;
        }

        // Run without capture_outputs(), whose subscriptions were deliberately removed.
        f.m_last_output -= 10000;
        f.m_last_status -= 100000;
        test.m_sample.timestamp_sample += 4000;
        clock_us = test.m_sample.timestamp = test.m_sample.timestamp_sample;
        expect(test.m_imu_pub.publish(test.m_sample), "publish next IMU with no output subscribers");
        f.Run();
        expect(!f.m_session.fault() && f.m_publication_failures == errors,
               "ordinary subscriber absence is not delivery or estimation failure");
        for (std::size_t i = 0; i < test.m_outputs.size(); ++i)
        {
            test.m_outputs[i] = orb_subscribe(test.m_topics[i]);
            expect(test.m_outputs[i] >= 0, "new subscriber can inspect retained publication");
        }
        for (auto const & message : test.read_outputs())
        {
            expect(output_epoch(message) == clock_us, "uORB retains fresh data even without previous subscribers");
        }
    }

    static void output_restart_messages()
    {
        std::array<int, 7> retained{};
        std::array<orb_id_t, 7> topics{};
        {
            InsSessionTest old;
            old.warmup();
            topics = old.m_topics;
            for (std::size_t i = 0; i < topics.size(); ++i)
            {
                retained[i] = orb_subscribe(topics[i]);
                TopicBytes message{};
                expect(retained[i] >= 0 && orb_copy(topics[i], retained[i], message.data()) == 0 &&
                           output_epoch(message) != 0,
                       "external subscriber retains a real old estimate across owner destruction");
            }
        }
        InsSessionTest replacement;
        check_initial_outputs(retained);
        expect(!replacement.m_filter.m_session.initialized(), "restart advertises no initialized estimator");
        for (int subscription : retained)
        {
            expect(orb_unsubscribe(subscription) == 0, "release external restart observer");
        }
    }

    static void output_missing_datum()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        auto const P = session.covariance();
        vehicle_local_position_s local{};
        vehicle_global_position_s global{};
        auto publish = [&]()
        {
            f.m_last_output = 0;
            f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
            expect(orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local) == 0 &&
                       orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global) == 0,
                   "read local and global positions after publication");
        };

        publish();
        expect(global.alt_valid && local.z_valid, "both altitude references available before displacement");

        auto const reference = local.ref_alt;
        auto const check_withdrawal = [&]()
        {
            publish();
            expect(!global.alt_valid && std::isnan(global.alt) && global.lat_lon_valid &&
                       std::isfinite(global.alt_ellipsoid),
                   "withdraw only the current MSL value and validity");
            expect(local.z_global && local.ref_alt == reference && std::isfinite(reference) && local.z_valid &&
                       std::isfinite(local.z),
                   "keep the fixed reference and supported relative height");
        };

        auto & age = session.m_settings.origin.datum_maximum_age_us;
        auto const configured_age = age;
        age = 1U;
        check_withdrawal();
        age = configured_age;

        // Move only the current estimate beyond the datum, inside the working frame.
        auto const offset = FormalEskf::vector3(1100., 0., 0.);
        expect(session.m_output.apply_reset({}, {}, offset), "displace the output predictor");
        check_withdrawal();

        expect(session.m_output.apply_reset({}, {}, -offset), "restore the output predictor");
        // The current point has returned, but the delayed estimate is still outside.
        auto const position = session.m_state.p_n;
        session.m_state.p_n = position + offset;
        check_withdrawal();

        session.m_state.p_n = position;
        publish();
        expect(global.alt_valid && std::isfinite(global.alt) && local.z_valid,
               "both endpoints back in range restore MSL without a new fix");

        session.m_height_datum = {}; // Publication-boundary loss, not synthetic sensor qualification.
        publish();
        expect(local.timestamp == clock_us && local.xy_global && !local.z_global && local.ref_timestamp != 0 &&
                   std::isfinite(local.ref_lat) && std::isfinite(local.ref_lon) && std::isnan(local.ref_alt),
               "missing MSL datum leaves independent horizontal reference usable");
        expect(global.timestamp == clock_us && global.lat_lon_valid && std::isfinite(global.alt_ellipsoid) &&
                   !global.alt_valid && std::isnan(global.alt),
               "geographic global output retains ellipsoid height and never invents MSL zero");
        expect(same_bits(P, session.covariance()) && !session.fault(),
               "missing datum is not a covariance or IMU fault");
    }

    static void output_speed_domain()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        MulticopterPositionControl control;

        // Keep the same qualified fix and frame. Vary only one endpoint of
        // the admission check, without fabricating a capability or wire flag.
        auto check = [&](bool admitted)
        {
            auto const validity = session.output_validity(clock_us);
            expect(validity.healthy && validity.capabilities.attitude.available &&
                       session.body_output().geographic_available,
                   "the point remains computable and the attitude remains supported");
            expect(validity.navigation == admitted && validity.capabilities.global_position.available == admitted,
                   "both the current and delayed speed must be in range");

            f.m_last_output = 0;
            f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
            for (int index : {1, 2, 3})
            {
                bool updated{};
                expect(orb_check(test.m_outputs[index], &updated) == 0 && updated, "fresh navigation publication");
            }
            vehicle_local_position_s local{};
            vehicle_global_position_s global{};
            vehicle_odometry_s odometry{};
            expect(orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local) == 0 &&
                       orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global) == 0 &&
                       orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry) == 0,
                   "read navigation publications at the speed boundary");
            auto const time = session.output_predictor().current().time_us;
            expect(local.timestamp_sample == time && global.timestamp_sample == time &&
                       odometry.timestamp_sample == time && std::isfinite(odometry.q[0]),
                   "retain attitude and sample time through withdrawal");
            expect(std::isfinite(global.lat) && std::isfinite(global.lon) && global.lat_lon_valid == admitted &&
                       global.alt_valid == admitted && local.xy_valid == admitted && local.v_xy_valid == admitted &&
                       local.z_valid == admitted && local.v_z_valid == admitted,
                   "finite coordinates must not grant translation support");
            auto const states = control.set_vehicle_states(local, .004f);
            auto supported = [admitted](float x) { return admitted ? std::isfinite(x) : std::isnan(x); };
            for (int axis = 0; axis < 3; ++axis)
            {
                expect(supported(states.position(axis)) && supported(states.velocity(axis)) &&
                           supported(odometry.position[axis]) && supported(odometry.velocity[axis]),
                       "only supported translation reaches controller state and odometry");
            }
        };

        check(true);
        auto const saved = session.m_state.v_n;
        auto & predictor = session.m_output;
        constexpr double limit = 100.;
        for (double speed : {std::nextafter(limit, 0.), limit, std::nextafter(limit, INFINITY)})
        {
            auto const velocity = FormalEskf::vector3(speed, 0., 0.);
            session.m_state.v_n = velocity;
            check(speed <= limit);
            session.m_state.v_n = saved;
            check(true);

            // Start from zero so the reset addition cannot consume the one-ULP step.
            auto const current = predictor.current().v_n;
            expect(predictor.apply_reset({}, -current, {}) && predictor.apply_reset({}, velocity, {}),
                   "set the current velocity independently");
            check(speed <= limit);
            expect(predictor.apply_reset({}, -velocity, {}) && predictor.apply_reset({}, current, {}),
                   "restore the predictor velocity");
            check(true);
        }
    }

    static void output_vertical_mapping()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto const body = f.m_session.body_output();
        auto const variance = f.m_session.navigation_variances();
        auto const imu = FormalEskf::decode_imu(test.m_sample).mean_rates();
        MulticopterPositionControl control;
        for (bool height : {false, true})
        {
            for (bool velocity : {false, true})
            {
                // Wire mapping only; I-05/I-09 establish actual sensor-derived capabilities.
                auto validity = f.m_session.output_validity(clock_us);
                validity.height = height;
                validity.vertical_velocity = velocity;
                validity.capabilities.msl_altitude.available = height;
                auto const local = f.publish_local_position(clock_us, imu, body, validity, variance);
                f.publish_odometry(clock_us, imu, body, validity, variance);
                f.publish_global_position(clock_us, local, body, validity);
                vehicle_odometry_s odometry{};
                vehicle_global_position_s global{};
                orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
                orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
                vehicle_local_position_s received{};
                expect(orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &received) == 0 &&
                           received.timestamp_sample == local.timestamp_sample,
                       "read the published controller input");
                bool const supported = height || velocity;
                expect(received.z_valid == supported && received.v_z_valid == supported,
                       "local z/vz retain the explicit PX4 compatibility OR");
                auto const states = control.set_vehicle_states(received, .004f);
                expect(
                    supported ? (states.position(2) == local.z && std::isfinite(states.velocity(2)))
                              : (std::isnan(states.position(2)) && std::isnan(states.velocity(2))),
                    "pinned position controller admits both local states with either support and neither without it");
                expect((height ? std::isfinite(odometry.position[2]) : std::isnan(odometry.position[2])) &&
                           (height ? std::isfinite(odometry.position_variance[2])
                                   : std::isnan(odometry.position_variance[2])) &&
                           (velocity ? std::isfinite(odometry.velocity[2]) : std::isnan(odometry.velocity[2])) &&
                           (velocity ? std::isfinite(odometry.velocity_variance[2])
                                     : std::isnan(odometry.velocity_variance[2])) &&
                           global.alt_valid == height,
                       "local compatibility does not promote independent odometry/global capabilities");
                expect(std::isnan(local.unaided_heading) && std::isnan(local.dist_bottom) &&
                           std::isnan(local.dist_bottom_var) && !local.dist_bottom_valid && std::isinf(local.vxy_max) &&
                           std::isinf(local.vz_max) && std::isnan(global.terrain_alt),
                       "unsupported producers do not report measured zero or finite control limits");
            }
        }
    }

    static void output_covariance_blocks()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        constexpr double latitude = 47.400742, longitude = 8.548594, height = 600.;
        auto const base = oracle_ned(47.397742, 8.545594);
        auto const A = oracle_ned(latitude, longitude) * base.transpose();
        matrix::Euler<double> const angles(.6, -.3, .4);
        matrix::Dcm<double> const R(angles);
        matrix::Quaternion<double> const q(angles);
        matrix::Vector3<double> const offset(.2, -.1, .3);
        auto const body = base * (oracle_ecef(latitude, longitude, height) - oracle_ecef(47.397742, 8.545594, 535.));
        matrix::Vector3<double> const imu = body + R * offset;
        expect(formal_eskf::succeeded(
                   FormalEskf::quaternion_type::from_coefficients(q(0), q(1), q(2), q(3), 1e-6, session.m_state.q_nb)),
               "explicit tilted delayed covariance prior");
        for (std::size_t i = 0; i < 3; ++i)
        {
            session.m_sensor_positions.imu_b(i) = offset(i);
            session.m_state.p_n(i) = imu(i);
        }
        // Keep the real newer predictor near the origin, with its different attitude.
        expect(std::abs(session.output_predictor().current().q_nb.coefficients()(1) - q(1)) > .1,
               "current and delayed attitude are distinguishable");
        double const blocks[3][9] = {{9., 1.5, 2., 1.5, 16., -.7, 2., -.7, 25.},
                                     {.4, .08, .04, .08, .9, -.06, .04, -.06, 1.6},
                                     {.02, .001, .002, .001, .04, -.003, .002, -.003, .01}};
        session.m_covariance = FormalEskf::covariance_type::identity() * .1;
        std::array<matrix::SquareMatrix<double, 3>, 3> expected;
        for (std::size_t block = 0; block < 3; ++block)
        {
            matrix::SquareMatrix<double, 3> P;
            for (std::size_t row = 0; row < 3; ++row)
            {
                for (std::size_t col = 0; col < 3; ++col)
                {
                    P(row, col) = blocks[block][3 * row + col];
                    session.m_covariance(3 * block + row, 3 * block + col) = P(row, col);
                }
            }
            matrix::SquareMatrix<double, 3> const transform = block == 2 ? A * R : A;
            expected[block] = transform * P * transform.transpose();
        }
        auto const prior = session.covariance();
        auto const variance = session.navigation_variances();
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            expect(std::abs(variance.position(axis) - expected[0](axis, axis)) < 1e-10 &&
                       std::abs(variance.velocity(axis) - expected[1](axis, axis)) < 1e-10 &&
                       std::abs(variance.attitude(axis) - expected[2](axis, axis)) < 1e-10,
                   "independent delayed body-point oracle rotates full correlated blocks");
        }
        f.m_last_output = session.output_predictor().current().time_us - 10000;
        f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
        vehicle_local_position_s local{};
        vehicle_odometry_s odometry{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
        expect(local.timestamp == clock_us && odometry.timestamp == clock_us,
               "correlated prior reaches real navigation publishers");
        expect(std::abs(double(local.eph) - std::sqrt(expected[0](0, 0) + expected[0](1, 1))) < 2e-6 &&
                   std::abs(double(local.epv) - std::sqrt(expected[0](2, 2))) < 2e-6 &&
                   std::abs(double(local.evh) - std::sqrt(expected[1](0, 0) + expected[1](1, 1))) < 2e-6 &&
                   std::abs(double(local.evv) - std::sqrt(expected[1](2, 2))) < 2e-6 &&
                   std::abs(double(local.heading_var) - expected[2](2, 2)) < 4e-6 &&
                   std::abs(double(local.tilt_var) - expected[2](0, 0) - expected[2](1, 1)) < 4e-6,
               "published standard deviations and rotation proxies preserve delayed covariance provenance");
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            expect(std::abs(double(odometry.position_variance[axis]) - expected[0](axis, axis)) < 4e-6 &&
                       std::abs(double(odometry.velocity_variance[axis]) - expected[1](axis, axis)) < 4e-6 &&
                       odometry.orientation_variance[axis] == float(prior(6 + axis, 6 + axis)),
                   "odometry rotates position/velocity but retains body-local orientation covariance");
        }
        expect(same_bits(prior, session.covariance()), "output mapping does not rewrite core covariance");
    }

    static void output_read_only()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        expect(session.reset_output(
                   {}, FormalEskf::vector3(.2, -.1, .3), FormalEskf::vector3(1., -2., .5),
                   {.horizontal_position = true, .velocity = true, .vertical_velocity = true, .height_count = 1}),
               "nonzero recorded reset precedes repeated publications");
        auto const state = session.state();
        auto const P = session.covariance();
        auto const current = session.output_predictor().current();
        auto const delayed = session.fusion_time_us();
        auto const predictions = session.statistics().predictions;
        auto const updates = session.m_gnss.corrections;
        auto const resets = session.resets();
        auto const entries = session.imu_history().entries();
        auto const imu = FormalEskf::decode_imu(test.m_sample).mean_rates();
        for (unsigned iteration = 0; iteration < 3; ++iteration)
        {
            clock_us += 1;
            f.m_last_output = current.time_us - 10000; // Exercise mapping without a new estimator sample.
            f.publish_attitude(clock_us);
            f.publish(imu);
            f.publish_status(clock_us);
            auto const messages = test.read_outputs();
            for (std::size_t i = 0; i < messages.size(); ++i)
            {
                expect(output_epoch(messages[i]) == clock_us &&
                           output_epoch(messages[i], true) == (i < 4 ? current.time_us : delayed),
                       "fresh delivery time never retimes the underlying estimator sample");
            }
        }
        auto const before_expiry = test.read_outputs();
        clock_us += 100000;
        f.publish_attitude(clock_us);
        f.publish(imu);
        f.publish_status(clock_us);
        auto const expired = test.read_outputs();
        for (std::size_t i = 0; i < 4; ++i)
        {
            expect(expired[i] == before_expiry[i], "wall-time expiry cannot refresh stale attitude/navigation");
        }
        estimator_status_s status{};
        estimator_sensor_bias_s bias{};
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &bias);
        expect(status.timestamp == clock_us && status.timestamp_sample == delayed &&
                   (status.solution_status_flags & 0x3f) == 0 && !bias.accel_bias_valid && !bias.gyro_bias_valid,
               "throttled status may report fresh withdrawal with the old sample epoch");
        expect(same_bits(state.p_n, session.state().p_n) && same_bits(state.v_n, session.state().v_n) &&
                   same_bits(state.q_nb.coefficients(), session.state().q_nb.coefficients()) &&
                   same_bits(state.b_a, session.state().b_a) && same_bits(state.b_g, session.state().b_g) &&
                   same_bits(P, session.covariance()) && session.fusion_time_us() == delayed &&
                   session.output_predictor().current().time_us == current.time_us &&
                   same_bits(current.p_n, session.output_predictor().current().p_n) &&
                   same_bits(current.v_n, session.output_predictor().current().v_n) &&
                   same_bits(current.q_nb.coefficients(), session.output_predictor().current().q_nb.coefficients()) &&
                   session.statistics().predictions == predictions && session.m_gnss.corrections == updates &&
                   session.imu_history().entries() == entries &&
                   session.resets().odometry_count == resets.odometry_count &&
                   session.resets().attitude_count == resets.attitude_count &&
                   session.resets().position_count == resets.position_count &&
                   session.resets().height_count == resets.height_count &&
                   session.resets().velocity_count == resets.velocity_count &&
                   session.resets().vertical_velocity_count == resets.vertical_velocity_count &&
                   same_bits(session.resets().position_delta, resets.position_delta) &&
                   same_bits(session.resets().velocity_delta, resets.velocity_delta) &&
                   same_bits(session.resets().attitude_delta.coefficients(), resets.attitude_delta.coefficients()) &&
                   session.resets().height_delta == resets.height_delta &&
                   session.resets().vertical_velocity_delta == resets.vertical_velocity_delta,
               "publication and expiry preserve estimation progress and nonzero reset records");
    }

    static void resource_failures()
    {
        {
            FormalEskf filter;
            dependency_failures.init_mutex = &filter.m_diagnostics_mutex;
            expect(!filter.init() && !filter.m_diagnostics_ready, "mutex setup failure prevents callback startup");

            dependency_failures.init_mutex = nullptr;
        }

        {
            dependency_failures.perf = true;
            FormalEskf filter;
            dependency_failures.perf = false;
            expect(!filter.init(), "perf allocation failure prevents callback startup");
        }

        for (orb_id_t topic : {ORB_ID(vehicle_attitude), ORB_ID(vehicle_local_position),
                               ORB_ID(vehicle_global_position), ORB_ID(vehicle_odometry), ORB_ID(estimator_status),
                               ORB_ID(estimator_status_flags), ORB_ID(estimator_sensor_bias)})
        {
            FormalEskf filter;
            dependency_failures.publication = topic;
            expect(!filter.init(), "each failed topic preparation prevents startup");

            dependency_failures.publication = nullptr;
        }

        dependency_failures.allocation = true;
        expect(FormalEskf::task_spawn(0, nullptr) == PX4_ERROR && FormalEskf::get_instance() == nullptr,
               "module allocation failure returns an error without constructing a session");

        dependency_failures.allocation = false;
    }

    static void diagnostic_contention()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        FormalEskf::Diagnostics before, after;
        expect(f.read_diagnostics(before), "read coherent pre-contention snapshot");

        auto const predictions = f.m_session.m_statistics.predictions;
        expect(pthread_mutex_lock(&f.m_diagnostics_mutex) == 0, "hold snapshot exchange");

        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(f.m_session.m_statistics.predictions == predictions + 1U && f.m_diagnostics.sequence == before.sequence,
               "busy diagnostics skip only snapshot, never block a real Run update");
        expect(pthread_mutex_unlock(&f.m_diagnostics_mutex) == 0, "release snapshot exchange");

        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(f.read_diagnostics(after) && after.sequence == before.sequence + 2U &&
                   after.skipped == before.skipped + 1U && after.sample_time_us == f.m_session.m_time_us,
               "later snapshot exposes missed sequence and resumes with current state");

        dependency_failures.lock_mutex = &f.m_diagnostics_mutex;
        auto const old_sequence = after.sequence;
        expect(!f.read_diagnostics(after) && after.sequence == old_sequence,
               "failed reader does not expose live state");

        dependency_failures.lock_mutex = nullptr;
        dependency_failures.trylock_mutex = &f.m_diagnostics_mutex;
        f.update_diagnostics(clock_us);
        dependency_failures.trylock_mutex = nullptr;
        f.update_diagnostics(clock_us);
        expect(f.read_diagnostics(after) && after.exchange_errors == 1U && !f.m_session.m_fault,
               "exchange error is observable and does not stop estimation");
    }

    static void diagnostic_concurrency()
    {
        InsSessionTest test;
        auto & f = test.m_filter;
        std::atomic<bool> ready{false}, done{false};
        std::atomic<unsigned> incoherent{0U}, reads{0U};
        std::thread reader(
            [&]
            {
                FormalEskf::Diagnostics view;
                while (!done.load())
                {
                    if (f.read_diagnostics(view))
                    {
                        ++reads;
                        if (view.position[0] != double(view.predictions) || view.velocity[0] != -view.position[0] ||
                            view.sample_time_us != view.predictions)
                        {
                            ++incoherent;
                        }
                    }

                    ready.store(true);
                }
            });
        while (!ready.load())
        {
            std::this_thread::yield();
        }

        for (unsigned i = 1U; i <= 20000U; ++i)
        {
            f.m_session.m_statistics.predictions = i;
            f.m_session.m_time_us = i;
            f.m_session.m_state.p_n(0) = i;
            f.m_session.m_state.v_n(0) = -double(i);
            f.update_diagnostics(i);
        }

        done.store(true);
        reader.join();
        expect(reads.load() > 0U && incoherent.load() == 0U,
               "concurrent reader never sees mixed diagnostic generations");

        f.update_diagnostics(clock_us);
        FormalEskf::Diagnostics final;
        expect(f.read_diagnostics(final) && final.predictions == 20000U,
               "final snapshot remains readable after contention");
    }

    static void diagnostic_shutdown()
    {
        auto * instance = new FormalEskf();
        FormalEskf::_object.store(instance);
        FormalEskf::_task_id = FormalEskf::task_id_is_work_queue;
        expect(instance->init(), "initialize session for normal module shutdown");

        // ModuleBase::status_command holds this lifecycle guard through print_status.
        expect(pthread_mutex_lock(&px4_modules_mutex) == 0, "hold the real module reader lifetime guard");

        FormalEskf::Diagnostics view;
        expect(instance->read_diagnostics(view), "read snapshot before shutdown");

        instance->request_stop();
        std::atomic<bool> stop_requested{false};
        std::thread owner(
            [&]
            {
                stop_requested.store(true);
                instance->Run(); // unregisters, cancels and deletes under ModuleBase's lifecycle lock.
            });
        while (!stop_requested.load())
        {
            std::this_thread::yield();
        }

        expect(FormalEskf::get_instance() == instance, "reader lifecycle guard prevents concurrent destruction");
        expect(pthread_mutex_unlock(&px4_modules_mutex) == 0, "release module reader lifetime guard");

        owner.join();
        expect(FormalEskf::get_instance() == nullptr && FormalEskf::_task_id == -1,
               "normal shutdown releases session after diagnostic reader exits");
    }

    void set_horizontal_aiding(bool enabled)
    {
        // Establish the preceding GNSS phase's lifecycle state. Magnetic tests
        // exercise fuse_mag(), not GNSS qualification or its numerical update.
        using Gnss = formal_eskf::runtime::GnssFusion;
        m_filter.m_session.m_gnss.lifecycle.reset();
        if (enabled)
        {
            Gnss::Conditions conditions;
            conditions.horizontal_position = {true, true, true};
            expect(formal_eskf::succeeded(m_filter.m_session.m_gnss.lifecycle.update(
                       clock_us, conditions, formal_eskf::px4::profile::gnss::timing,
                       {clock_us, formal_eskf::runtime::GnssQualityDecision::accepted})),
                   "prepare horizontal aiding context");
            expect(formal_eskf::succeeded(m_filter.m_session.m_gnss.lifecycle.record_fusion(
                       Gnss::Group::horizontal_position, clock_us, formal_eskf::runtime::FusionDecision::fused)),
                   "prepare preceding fusion feedback");
        }
    }

    void prepare_magnetic(bool aided = true)
    {
        auto & filter = m_filter;
        filter.m_session.m_time_us = clock_us;
        filter.m_session.m_covariance = FormalEskf::covariance_type::identity() * 0.01;
        filter.m_session.m_initialized = true;
        filter.m_session.m_msl_initialized = true;
        expect(formal_eskf::succeeded(filter.m_session.m_tilt_alignment.update({}, FormalEskf::matrix3_type{})),
               "magnetic-owner fixture supplies completed tilt");

        filter.m_session.m_origin.projection.set_origin(47.397742, 8.545594, clock_us);
        filter.m_session.m_origin.time_us = clock_us;
        expect(formal_eskf::succeeded(filter.m_session.m_navigation_frame.initialize({47.397742, 8.545594, 535.})) &&
                   filter.m_session.update_height_datum(clock_us, {47.397742, 8.545594, 535.}, 488.),
               "prepare magnetic geometric frame and datum");

        filter.m_session.m_mag_model_origin_time = clock_us;
        filter.m_mag.device_id = 301U;
        filter.m_mag.magnetometer_ga[0] = 0.3f;
        filter.m_mag.magnetometer_ga[2] = 0.4f;
        auto const field = FormalEskf::vector3(100. * double(filter.m_mag.magnetometer_ga[0]), 0.,
                                               100. * double(filter.m_mag.magnetometer_ga[2]));
        expect(formal_eskf::succeeded(
                   filter.m_session.m_magnetic_model.initialize(clock_us, {false, false, 0.}, field, {})),
               "seed magnetic north without an independent health model");

        filter.m_session.m_magnetic.sample_time_us = clock_us;
        filter.m_session.m_magnetic.source = {301U, 0U, 1U};
        filter.m_session.m_magnetic.lifecycle.reset(filter.m_session.m_magnetic.source);
        filter.m_session.m_magnetic.heading.reset_heading();
        filter.m_session.m_heading_aligned = true;
        filter.m_session.m_heading_reference_id = 1;
        filter.m_session.m_heading_reference = formal_eskf::runtime::InsCapabilities::HeadingReference::magnetic_north;
        filter.update_innovations();
        filter.m_land.landed = true;
        filter.m_land.at_rest = true;
        set_horizontal_aiding(aided);
    }

    void magnetic_tick(bool new_sample = true, std::uint64_t interval = 10000U, bool fresh_context = true)
    {
        clock_us += interval;
        m_filter.m_session.m_time_us = clock_us;
        if (new_sample)
        {
            m_filter.m_mag.timestamp_sample = clock_us;
        }

        if (fresh_context)
        {
            m_filter.m_land.timestamp = clock_us;
        }

        m_filter.m_session.m_magnetic.input = {m_filter.m_mag.timestamp_sample, 0, 0, 0,
                                               FormalEskf::decode_magnetic(m_filter.m_mag)};
        m_filter.m_session.m_context = {m_filter.land_state(), m_filter.vehicle_state()};
        m_filter.m_session.m_magnetic.context =
            m_filter.m_session.startup_context(m_filter.m_session.m_time_us, 3000000U);
        fuse_mag(m_filter);
        snapshot("magnetic-phase");
    }

    void start_magnetic()
    {
        for (unsigned i = 0U; i < 101U; ++i)
        {
            magnetic_tick();
            expect(m_filter.m_session.m_magnetic.corrections == 0U &&
                       std::max(m_filter.m_session.m_magnetic.lifecycle.state().last_fuse_time_us,
                                m_filter.m_session.m_magnetic.lifecycle.state().last_reset_time_us) == 0U,
                   "strict startup health does not invent fusion");
        }

        magnetic_tick();
        expect(!m_filter.m_session.m_fault && m_filter.m_session.m_magnetic.corrections == 1U &&
                   m_filter.m_session.magnetic_heading_aiding(),
               "first qualified sample executes real magnetic correction");
    }

    void magnetic_outputs()
    {
        if (!m_filter.m_session.m_fault)
        {
            m_filter.publish({});
        }

        m_filter.publish_status(clock_us);
        capture_outputs();
    }

    static void magnetic_outage(bool aided)
    {
        InsSessionTest test;
        test.prepare_magnetic(aided);
        test.start_magnetic();
        auto & filter = test.m_filter;
        auto const progress = std::max(filter.m_session.m_magnetic.lifecycle.state().last_fuse_time_us,
                                       filter.m_session.m_magnetic.lifecycle.state().last_reset_time_us);
        test.magnetic_tick(false, 1000000U);
        expect(!filter.m_session.m_magnetic.lifecycle.state().active && filter.m_session.m_heading_aligned == aided &&
                   std::max(filter.m_session.m_magnetic.lifecycle.state().last_fuse_time_us,
                            filter.m_session.m_magnetic.lifecycle.state().last_reset_time_us) == progress,
               "data timeout preserves progress and clears only unaided heading alignment");

        test.magnetic_outputs();
        test.magnetic_tick();
        expect(!filter.m_session.m_fault && filter.m_session.m_resets.attitude_count == (aided ? 0U : 1U) &&
                   filter.m_session.m_magnetic.corrections == (aided ? 2U : 1U),
               "returning data resumes aided fusion or performs one unaided heading reset");
        expect(filter.m_session.m_resets.odometry_count == filter.m_session.m_resets.attitude_count,
               "heading reset reaches odometry bookkeeping exactly once");

        test.magnetic_outputs();
        test.magnetic_tick();
        expect(filter.m_session.m_magnetic.corrections == (aided ? 3U : 2U),
               "ordinary fusion follows reset on the next sample");
    }

    enum class MagneticInputCase
    {
        stale,
        future,
        duplicate,
        non_finite,
        zero_field,
        invalid_device
    };

    static void magnetic_input(MagneticInputCase scenario)
    {
        InsSessionTest test;
        test.prepare_magnetic();
        test.start_magnetic();
        auto & filter = test.m_filter;
        auto const before = filter.m_session.m_covariance;
        auto const seen = filter.m_session.m_magnetic.sample_time_us;
        auto const lookups = filter.m_session.m_magnetic_model.lookup_count();
        bool received = true;
        switch (scenario)
        {
        case MagneticInputCase::stale:
            clock_us += 600000U;
            filter.m_mag.timestamp_sample = clock_us - 500000U;
            received = false;
            break;
        case MagneticInputCase::future:
            filter.m_mag.timestamp_sample = clock_us + 20000U;
            received = false;
            break;
        case MagneticInputCase::duplicate:
            received = false;
            break;
        case MagneticInputCase::non_finite:
            filter.m_mag.magnetometer_ga[0] = std::numeric_limits<float>::quiet_NaN();
            break;
        case MagneticInputCase::zero_field:
            filter.m_mag.magnetometer_ga[0] = 0.f;
            filter.m_mag.magnetometer_ga[2] = 0.f;
            break;
        case MagneticInputCase::invalid_device:
            filter.m_mag.device_id = 0U;
            break;
        }

        test.magnetic_tick(received, scenario == MagneticInputCase::stale ? 0U : 10000U);
        expect(!filter.m_session.m_fault && filter.m_session.m_magnetic.corrections == 1U &&
                   same_bits(before, filter.m_session.m_covariance),
               "inadmissible magnetic sample does not alter state or latch a numerical fault");
        expect(filter.m_session.m_magnetic_model.lookup_count() == lookups,
               "inadmissible magnetic data cannot trigger geographic lookup");

        bool const consumed = scenario != MagneticInputCase::future && scenario != MagneticInputCase::duplicate;
        expect((filter.m_session.m_magnetic.sample_time_us > seen) == consumed &&
                   filter.m_session.m_statistics.rejections == (consumed ? 1U : 0U),
               "admission watermark and rejection count distinguish arrivals from pending/duplicate data");

        test.magnetic_outputs();
        if (scenario == MagneticInputCase::future)
        {
            test.magnetic_tick(false);
            expect(filter.m_session.m_magnetic.corrections == 2U,
                   "future observation becomes eligible at its timestamp");

            test.magnetic_tick(false);
            expect(filter.m_session.m_magnetic.corrections == 2U, "eligible observation is not reused");
        }

        if (scenario == MagneticInputCase::stale)
        {
            test.magnetic_tick(false, 400000U);
            expect(!filter.m_session.m_magnetic.lifecycle.state().active,
                   "late arrival does not postpone no-data timeout");
        }
    }

    enum class MagneticSourceCase
    {
        ground,
        aided_air,
        unaided_air,
        unknown,
        stale_land,
        land_overrides_arming
    };

    static void magnetic_source(MagneticSourceCase scenario)
    {
        InsSessionTest test;
        test.prepare_magnetic(scenario != MagneticSourceCase::unaided_air);
        test.start_magnetic();
        auto & filter = test.m_filter;
        ++filter.m_mag.calibration_count;
        filter.m_land.landed =
            scenario == MagneticSourceCase::ground || scenario == MagneticSourceCase::land_overrides_arming;
        bool const fresh_land = scenario != MagneticSourceCase::unknown && scenario != MagneticSourceCase::stale_land;
        if (!fresh_land)
        {
            filter.m_land.timestamp = clock_us - 3000000U;
        }

        if (scenario == MagneticSourceCase::stale_land || scenario == MagneticSourceCase::land_overrides_arming)
        {
            filter.m_vehicle_status.timestamp = clock_us;
            filter.m_vehicle_status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
        }

        for (unsigned i = 0U; i < 4U; ++i)
        {
            test.magnetic_tick(true, 10000U, fresh_land);
        }

        bool const reset = scenario == MagneticSourceCase::ground || scenario == MagneticSourceCase::unaided_air ||
                           scenario == MagneticSourceCase::land_overrides_arming;
        bool const pending = scenario == MagneticSourceCase::unknown;
        expect(!filter.m_session.m_fault && filter.m_session.m_resets.attitude_count == (reset ? 1U : 0U) &&
                   filter.m_session.m_magnetic.corrections == ((!reset && !pending) ? 2U : 1U),
               "source recovery uses ground/air/unknown context with fresh land overriding arming");

        if (reset)
        {
            expect(filter.m_magnetic_ratios[0].filtered == 0. &&
                       filter.m_magnetic_ratios[0].time_us ==
                           filter.m_session.m_magnetic.lifecycle.state().last_reset_time_us,
                   "magnetic heading reset clears signed diagnostic history");
        }

        test.magnetic_outputs();
        if (pending)
        {
            test.magnetic_tick();
            expect(filter.m_session.m_magnetic.corrections == 2U,
                   "known in-air context releases aided source recovery");
        }
    }

    static void magnetic_bias_and_field()
    {
        InsSessionTest test;
        test.prepare_magnetic();
        test.start_magnetic();
        auto & filter = test.m_filter;
        filter.m_session.m_covariance = FormalEskf::covariance_type::identity();
        filter.m_session.m_covariance(8U, 9U) = filter.m_session.m_covariance(9U, 8U) = 0.2;
        filter.m_session.m_covariance(8U, 12U) = filter.m_session.m_covariance(12U, 8U) = 0.2;
        filter.m_session.m_bias_learning_result.bias_update = {{false, false, false}, {true, true, true}};
        filter.m_mag.magnetometer_ga[1] = 0.01f;
        test.magnetic_tick();
        expect(filter.m_session.m_magnetic.corrections == 2U && filter.m_session.m_state.b_a(0U) == 0. &&
                   filter.m_session.m_state.b_g(0U) != 0. && filter.m_session.m_covariance(9U, 9U) == 1.,
               "magnetic correction forwards independent bias permissions");

        filter.m_session.m_state.b_a(0U) = -1.;
        filter.m_session.m_state.b_g(1U) = 1.;
        test.magnetic_tick();
        expect(filter.m_session.m_magnetic.corrections == 3U && filter.m_session.m_state.b_a(0U) == -0.4 &&
                   filter.m_session.m_state.b_g(1U) == 0.15,
               "successful correction applies deployment bias limits");

        filter.m_session.m_state.b_a(0U) = -1.;
        auto const before = filter.m_session.m_covariance;
        filter.m_mag.magnetometer_ga[2] = 1.f;
        test.magnetic_tick();
        expect(filter.m_session.m_magnetic.corrections == 3U && filter.m_session.m_state.b_a(0U) == -1. &&
                   same_bits(before, filter.m_session.m_covariance) &&
                   filter.m_session.m_magnetic.lifecycle.state().active && !filter.m_session.magnetic_heading_aiding(),
               "field rejection retains session and estimate without invoking bias limits");

        test.magnetic_outputs();
    }

    static void magnetic_timeout(bool disturbance)
    {
        InsSessionTest test;
        test.prepare_magnetic(false);
        test.start_magnetic();
        auto & filter = test.m_filter;
        filter.m_land.at_rest = false;
        filter.m_mag.magnetometer_ga[0] = 0.f;
        filter.m_mag.magnetometer_ga[1] = disturbance ? 3.f : 0.3f;
        filter.m_mag.magnetometer_ga[2] = disturbance ? 4.f : 0.4f;
        for (unsigned i = 0U; i < 701U; ++i)
        {
            test.magnetic_tick();
        }

        expect(!filter.m_session.m_fault && filter.m_session.m_resets.attitude_count == (disturbance ? 0U : 1U),
               "overdue fusion resets only while the field is qualified");

        if (disturbance)
        {
            expect(!filter.m_session.m_heading_aligned, "unqualified timeout clears unaided alignment");

            test.set_horizontal_aiding(true);
            filter.m_mag.magnetometer_ga[1] = 0.3f;
            filter.m_mag.magnetometer_ga[2] = 0.4f;
            for (unsigned i = 0U; i < 102U; ++i)
            {
                test.magnetic_tick();
            }

            expect(filter.m_session.m_resets.attitude_count == 1U,
                   "returning horizontal aiding does not bypass lost heading alignment");
        }

        expect(filter.m_session.m_heading_aligned && filter.m_session.m_resets.odometry_count == 1U,
               "successful heading reset restores alignment and notifies odometry");

        test.magnetic_outputs();
    }

    static void magnetic_failure(bool reset)
    {
        InsSessionTest test;
        test.prepare_magnetic(false);
        test.start_magnetic();
        auto & filter = test.m_filter;
        filter.m_session.m_covariance(0U, 0U) = -1.;
        auto const before = filter.m_session.m_covariance;
        if (reset)
        {
            ++filter.m_mag.calibration_count;
            for (unsigned i = 0U; i < 3U; ++i)
            {
                test.magnetic_tick();
            }
        }

        test.magnetic_tick();
        using Recovery = formal_eskf::runtime::MagnetometerFusion::RecoveryReason;
        expect(filter.m_session.m_fault && filter.m_session.m_statistics.errors == 1U &&
                   filter.m_session.m_magnetic.corrections == 1U && filter.m_session.m_resets.attitude_count == 0U &&
                   same_bits(before, filter.m_session.m_covariance),
               "numerical failure preserves estimate and success counters, recording one fault");
        expect(filter.m_session.m_magnetic.lifecycle.state().recovery_reason ==
                   (reset ? Recovery::reset_failed : Recovery::fusion_failed),
               "actual numerical result reaches lifecycle repair latch");

        test.magnetic_outputs();
    }

    static void magnetic_heading_history()
    {
        InsSessionTest test;
        test.prepare_magnetic();
        test.start_magnetic();
        auto & filter = test.m_filter;
        filter.m_land.at_rest = false;
        filter.m_mag.magnetometer_ga[0] = 0.f;
        filter.m_mag.magnetometer_ga[1] = 0.3f;
        for (unsigned i = 0U; i < 30U; ++i)
        {
            test.magnetic_tick();
        }

        expect(!filter.m_session.m_magnetic.heading.state().consistent && !filter.m_session.magnetic_heading_aiding(),
               "filtered heading inconsistency inhibits aided navigation updates");

        auto const updates = filter.m_session.m_magnetic.corrections;
        filter.m_mag.magnetometer_ga[0] = 0.3f;
        filter.m_mag.magnetometer_ga[1] = 0.f;
        for (unsigned i = 0U; i < 100U; ++i)
        {
            test.magnetic_tick();
        }

        expect(filter.m_session.m_magnetic.corrections == updates && filter.m_session.m_resets.attitude_count == 0U,
               "small innovation without excitation cannot restore heading consistency");

        for (unsigned i = 0U; i < 200U; ++i)
        {
            expect(formal_eskf::succeeded(
                       filter.m_session.m_magnetic.heading.update_acceleration(FormalEskf::vector3(1., 0., 0.), 0.01)),
                   "feed prediction acceleration to maneuver history");
        }

        test.magnetic_tick();
        expect(filter.m_session.m_magnetic.corrections == updates + 1U &&
                   filter.m_session.m_magnetic.heading.state().consistent,
               "maneuver evidence permits consistency recovery");

        filter.m_session.m_magnetic.heading.reset_acceleration();
        expect(filter.m_session.m_magnetic.heading.state().horizontal_acceleration == 0. &&
                   filter.m_session.m_magnetic.heading.state().consistent,
               "gap reset clears acceleration without heading loss");

        test.snapshot("magnetic-history");
        test.magnetic_outputs();
    }

    static void magnetic_model_lookup()
    {
        InsSessionTest test;
        test.prepare_magnetic();
        test.start_magnetic();
        auto & filter = test.m_filter;
        auto const field = filter.m_session.m_magnetic_model.observation_n();
        auto const lookups = filter.m_session.m_magnetic_model.lookup_count();
        filter.m_session.m_origin.time_us = clock_us;
        filter.m_mag.magnetometer_ga[0] = std::numeric_limits<float>::quiet_NaN();
        test.magnetic_tick();
        expect(filter.m_session.m_magnetic_model.lookup_count() == lookups &&
                   filter.m_session.m_mag_model_origin_time != filter.m_session.m_origin.time_us,
               "invalid input cannot consume pending origin lookup");

        filter.m_mag.magnetometer_ga[0] = 0.3f;
        test.magnetic_tick();
        expect(!filter.m_session.m_fault && filter.m_session.m_magnetic_model.lookup_count() == lookups + 1U &&
                   filter.m_session.m_mag_model_origin_time == filter.m_session.m_origin.time_us &&
                   filter.m_session.m_magnetic_model.available() &&
                   same_bits(field, filter.m_session.m_magnetic_model.observation_n()),
               "eligible sample invokes real WMM once, retaining separately selected observation field");

        test.magnetic_outputs();
    }

    static void magnetic_reference_change(bool geographic)
    {
        InsSessionTest test;
        test.prepare_magnetic();
        auto & filter = test.m_filter;
        auto const field = filter.m_session.m_magnetic_model.observation_n();
        FormalEskf::magnetic_model_type::sample_type model{0., std::atan2(field(2U), field(0U)),
                                                           formal_eskf::linalg::norm(field)};
        expect(formal_eskf::succeeded(
                   filter.m_session.m_magnetic_model.initialize(clock_us, {geographic, true, 0.}, field, model)),
               "seed independent geographic reference");

        test.start_magnetic();
        model.declination = 0.05;
        expect(filter.m_session.m_magnetic_model.update(clock_us + 10000U, model, true, true).changed,
               "adopt a changed reference before magnetic control");

        test.magnetic_tick();
        expect(!filter.m_session.m_fault && filter.m_session.m_resets.attitude_count == (geographic ? 1U : 0U) &&
                   filter.m_session.m_magnetic.corrections == (geographic ? 1U : 2U),
               "geographic revision resets resting heading; health-only revision retains correction reference");

        if (!geographic)
        {
            model.strength = 80.;
            expect(filter.m_session.m_magnetic_model.update(clock_us + 10000U, model, true, true).changed,
                   "adopt independent health strength");

            auto const before = filter.m_session.m_covariance;
            test.magnetic_tick();
            expect(filter.m_session.m_magnetic.corrections == 2U && filter.m_session.m_resets.attitude_count == 0U &&
                       filter.m_session.m_magnetic.observation.field.failures.strength &&
                       same_bits(before, filter.m_session.m_covariance),
                   "independent health model can reject a seed-matching observation without resetting yaw");
        }

        test.magnetic_outputs();
    }

    void prepare_gravity()
    {
        // Isolated phase fixture: supply the valid-seed premise explicitly.
        // Public Run startup/history behavior is exercised separately.
        m_filter.m_session.m_initialized = true;
        m_filter.m_session.m_time_us = m_sample.timestamp_sample;
        m_filter.m_session.m_covariance = FormalEskf::covariance_type::identity() * 0.0001;
        m_filter.m_land.timestamp = m_filter.m_session.m_time_us;
    }

    // Exercise the production gravity phase independently of earlier aiding.
    // Inputs satisfy IMU admission; invalid input periods are tested through Run().
    void gravity_sample(FormalEskf::imu_type const & imu, std::uint32_t angular_period = 5000U,
                        std::uint32_t acceleration_period = 5000U, std::uint8_t clipping = 0U)
    {
        FormalEskf::ImuInput input;
        input.angular_period_us = angular_period;
        input.acceleration_period_us = acceleration_period;
        input.accelerometer_clipping = clipping;
        input.time_us = m_filter.m_session.m_time_us;
        m_filter.m_session.m_context = {m_filter.land_state(), m_filter.vehicle_state()};
        m_filter.m_session.m_imu_context = m_filter.m_session.startup_context(m_filter.m_session.m_time_us, 2000000U);
        m_filter.m_session.fuse_gravity(input, imu, input.accelerometer_clipping);
        snapshot("gravity-phase");
    }

    enum class GravityCase
    {
        eligible,
        disabled,
        aided,
        high_force,
        rest_override,
        stale_rest,
        clipped,
        unaligned,
        unseeded
    };

    static void gravity_conditions(GravityCase scenario)
    {
        InsSessionTest test;
        if (scenario == GravityCase::aided)
        {
            test.warmup();
            test.m_filter.m_session.m_gravity.reset_samples();
        }
        else
        {
            test.prepare_gravity();
        }

        auto & filter = test.m_filter;
        FormalEskf::imu_type imu{-filter.m_session.m_parameters.gravity_n, {}};
        std::uint8_t clipping = 0U;
        switch (scenario)
        {
        case GravityCase::eligible:
            expect(formal_eskf::succeeded(formal_eskf::so3::exp<FormalEskf::backend_type>(
                       FormalEskf::vector3(0.02, 0., 0.), 1e-6, filter.m_session.m_state.q_nb)),
                   "construct tilted prior for production gravity correction");

            break;
        case GravityCase::disabled:
            filter.m_session.m_gravity_enabled = false;
            break;
        case GravityCase::aided:
            break;
        case GravityCase::high_force:
            imu.specific_force_b = imu.specific_force_b * 2.;
            break;
        case GravityCase::rest_override:
        case GravityCase::stale_rest:
            imu.specific_force_b = imu.specific_force_b * 2.;
            filter.m_land.at_rest = true;
            if (scenario == GravityCase::stale_rest)
            {
                filter.m_land.timestamp = filter.m_session.m_time_us - 2000001U;
            }

            break;
        case GravityCase::clipped:
            clipping = 1U;
            break;
        case GravityCase::unaligned:
            filter.m_session.m_covariance = FormalEskf::covariance_type::identity();
            break;
        case GravityCase::unseeded:
            filter.m_session.m_initialized = false;
            break;
        }

        auto const before = filter.m_session.m_covariance;
        auto const before_q = filter.m_session.m_state.q_nb.coefficients();
        auto const count = filter.m_session.m_gravity.corrections;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            test.gravity_sample(imu, 5000U, 5000U, clipping);
        }

        bool const eligible = scenario == GravityCase::eligible || scenario == GravityCase::rest_override ||
                              scenario == GravityCase::unaligned;
        bool const corrected = eligible && scenario != GravityCase::rest_override;
        auto const & report = filter.m_session.report(FormalEskf::session_type::Group::gravity);
        expect(!filter.m_session.m_fault && (filter.m_session.m_gravity.corrections > count) == corrected &&
                   filter.m_session.m_gravity_conditions.sample_eligible == eligible && report.gate_valid == eligible,
               "only eligible intervals reach the gate, and only a pass corrects the estimate");

        if (scenario == GravityCase::rest_override)
        {
            expect(report.outcome == formal_eskf::runtime::FusionDiagnostic::Outcome::rejected &&
                       report.test_ratio[2] > 1. && report.counts.rejected > 0,
                   "fresh rest bypasses the magnitude band but never authorizes a two-g observation");
        }

        bool const active = eligible || scenario == GravityCase::clipped;
        expect(filter.m_session.m_gravity.active == active, "mode activity is distinct from clipped sample rejection");

        if (!corrected)
        {
            expect(same_bits(before, filter.m_session.m_covariance) &&
                       same_bits(before_q, filter.m_session.m_state.q_nb.coefficients()),
                   "both inhibition and gate rejection preserve the prior");
        }

        if (scenario == GravityCase::eligible)
        {
            expect(filter.m_session.m_state.q_nb.q1() < before_q(1U),
                   "gravity correction reduces the injected roll error");
        }

        expect(filter.m_session.m_tilt_alignment.aligned() == (scenario != GravityCase::unaligned),
               "alignment evaluation remains independent of gravity enablement and sample eligibility");
    }

    static void gravity_history()
    {
        InsSessionTest test;
        test.prepare_gravity();
        auto & filter = test.m_filter;
        FormalEskf::imu_type imu{-filter.m_session.m_parameters.gravity_n, {}};
        filter.m_session.m_gravity_enabled = false;
        auto high_force = imu;
        high_force.specific_force_b = high_force.specific_force_b * 2.;
        test.gravity_sample(high_force);
        test.gravity_sample(high_force);
        expect(filter.m_session.m_gravity.samples == 1U && filter.m_session.m_tilt_alignment.aligned(),
               "disabled gravity still samples, filters magnitude and evaluates alignment");

        filter.m_session.m_gravity_enabled = true;
        test.gravity_sample(imu);
        test.gravity_sample(imu);
        expect(filter.m_session.m_gravity.corrections == 0U && !filter.m_session.m_gravity.active,
               "re-enabling retains LPF history and rejects the first gravity-sized observation");

        filter.m_session.reset_imu_observations();
        expect(filter.m_session.m_tilt_alignment.aligned(), "sample-history reset preserves estimator alignment");

        test.gravity_sample(imu);
        test.gravity_sample(imu);
        expect(filter.m_session.m_gravity.corrections == 1U,
               "reset discards old LPF history and permits the new observation");

        auto const emitted = filter.m_session.m_gravity.samples;
        test.gravity_sample(imu);
        filter.m_session.reset_imu_observations();
        test.gravity_sample(imu);
        expect(filter.m_session.m_gravity.samples == emitted, "partial intervals cannot cross a history reset");

        filter.m_session.m_gravity_enabled = false;
        test.gravity_sample(imu);
        expect(!filter.m_session.m_gravity.active, "disabled mode clears previously active gravity");
    }

    static void gravity_periods_and_bias()
    {
        InsSessionTest a, b;
        a.prepare_gravity();
        b.prepare_gravity();
        FormalEskf::imu_type imu{-a.m_filter.m_session.m_parameters.gravity_n, FormalEskf::vector3(0.5, 0., 0.)};
        auto equivalent = imu;
        equivalent.angular_rate_b(0) = 0.4;
        for (unsigned i = 0U; i < 2U; ++i)
        {
            a.gravity_sample(imu, 4000U, 5000U);
            b.gravity_sample(equivalent);
        }

        expect(same_bits(a.m_filter.m_session.m_covariance, b.m_filter.m_session.m_covariance) &&
                   same_bits(a.m_filter.m_session.m_state.q_nb.coefficients(),
                             b.m_filter.m_session.m_state.q_nb.coefficients()) &&
                   same_bits(a.m_filter.m_session.m_state.p_n, b.m_filter.m_session.m_state.p_n) &&
                   same_bits(a.m_filter.m_session.m_state.v_n, b.m_filter.m_session.m_state.v_n) &&
                   same_bits(a.m_filter.m_session.m_state.b_a, b.m_filter.m_session.m_state.b_a) &&
                   same_bits(a.m_filter.m_session.m_state.b_g, b.m_filter.m_session.m_state.b_g),
               "independent angle/velocity periods retain the same measured angle integral");

        auto & filter = a.m_filter;
        filter.m_session.m_state.b_a(0) = 1.;
        filter.m_session.m_state.b_g(1) = -1.;
        filter.m_session.m_bias_learning_result.bias_update = {{false, false, false}, {false, false, false}};
        auto const count = filter.m_session.m_gravity.corrections;
        a.gravity_sample(imu);
        a.gravity_sample(imu);
        expect(filter.m_session.m_gravity.corrections == count + 1U && filter.m_session.m_state.b_a(0) == 0.4 &&
                   filter.m_session.m_state.b_g(1) == -0.15,
               "gravity forwards bias inhibition and applies deployment limits after successful fusion");
    }

    enum class GravityFailure
    {
        tilt,
        sample,
        correction
    };

    static void gravity_failure(GravityFailure failure)
    {
        InsSessionTest test;
        test.prepare_gravity();
        auto & filter = test.m_filter;
        FormalEskf::imu_type imu{-filter.m_session.m_parameters.gravity_n, {}};
        if (failure == GravityFailure::tilt)
        {
            filter.m_session.m_covariance(6U, 6U) = std::numeric_limits<double>::quiet_NaN();
        }
        else if (failure == GravityFailure::sample)
        {
            imu.specific_force_b(0U) = std::numeric_limits<double>::quiet_NaN();
        }
        else
        {
            test.gravity_sample(imu);
            filter.m_session.m_parameters.gravity_n = {};
        }

        auto const before = filter.m_session.m_covariance;
        test.gravity_sample(imu);
        expect(filter.m_session.m_fault && filter.m_session.m_statistics.errors == 1U &&
                   filter.m_session.m_gravity.samples == 0U,
               "gravity phase failure is recorded once and does not publish a successful sample");
        expect(same_bits(before, filter.m_session.m_covariance),
               "failed alignment/correction preserves covariance, including NaN payloads");
        expect(filter.m_session.m_tilt_alignment.aligned() == (failure != GravityFailure::tilt) &&
                   filter.m_session.m_gravity.active == (failure == GravityFailure::correction),
               "failed correction preserves already evaluated alignment and mode activity");

        filter.publish_status(clock_us);
        test.capture_outputs();
        expect(filter.m_session.m_gravity.corrections == 0U, "failure cannot count as a correction");
    }

    static void gravity_in_run(bool enabled)
    {
        InsSessionTest test;
        test.m_filter.m_session.m_gravity_enabled = enabled;
        if (!enabled)
        {
            for (unsigned i = 0; i < 15000; ++i)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }

            expect(test.m_filter.m_session.initialized() && !test.m_filter.m_session.fault() &&
                       test.m_filter.m_session.tilt_alignment().aligned() == bool(ESKF_ZUPT) &&
                       test.m_filter.m_session.navigation_frame().initialized() == bool(ESKF_ZUPT) &&
                       test.m_filter.m_session.gravity().corrections == 0,
                   "disabled gravity stays inactive; enabled stationary velocity may align tilt and enable real GNSS");

            return;
        }

        test.warmup();
        auto const count = test.m_filter.m_session.m_gravity.corrections;
        test.m_send_gps = false;
        for (unsigned i = 0U; i < 2000U; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        expect(!test.m_filter.m_session.m_fault && test.m_filter.m_session.m_tilt_alignment.aligned() &&
                   (test.m_filter.m_session.m_gravity.corrections > count) == enabled,
               "Run releases gravity after GNSS aiding stops, respecting startup enablement");

        test.snapshot("gravity-after-gnss-stop");
        test.m_sample.timestamp_sample += 4000U;
        test.m_sample.delta_velocity_clipping = 8U;
        auto const horizon = test.m_filter.m_session.m_time_us;
        test.tick();
        expect(test.m_filter.m_session.m_time_us == horizon && test.m_filter.m_session.m_tilt_alignment.aligned() &&
                   test.m_filter.m_session.m_fault,
               "invalid IMU metadata faults before gravity without advancing the delayed horizon");

        test.snapshot("gravity-invalid-metadata");
    }

    static void accumulated_profile()
    {
        // The startup parameter must explicitly match the compiled profile.
        std::int32_t period = 10000;
        expect(param_set(param_find("FESKF_DT_US"), &period) == 0, "set aggregate filter interval");
        InsSessionTest test;
        auto & session = test.m_filter.m_session;
        unsigned fast_only = 0, fused = 0;
        for (unsigned i = 0; i < 8500; ++i)
        {
            bool const initialized = session.initialized();
            auto const covariance = session.covariance();
            auto const predictions = session.statistics().predictions;
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            if (!initialized)
            {
                continue;
            }
            expect(!session.fault() && session.output_predictor().current().time_us == test.m_sample.timestamp_sample,
                   "production Run propagates every raw vehicle_imu endpoint");
            if (session.statistics().predictions == predictions)
            {
                ++fast_only;
                expect(same_bits(covariance, session.covariance()), "raw-only Run leaves main covariance unchanged");
            }
            else
            {
                ++fused;
                expect(session.fusion_time_us() == session.output_predictor().fusion_time_us(),
                       "production Run completes feedback at the exact aggregate endpoint");
            }
        }
        expect(!session.fault() && fast_only > fused && fused > 1000 && session.gnss_state().corrections > 0,
               "accumulated production session initializes, aids and wraps history");
        expect(session.estimator_parameters().process_noise.specific_force_variance(0) == ESKF_CFG_AGG_ACCEL_VARIANCE &&
                   session.estimator_parameters().process_noise.angular_rate_variance(0) == ESKF_CFG_AGG_GYRO_VARIANCE,
               "explicit aggregate effective noise reaches production core");
        std::printf("Aggregate module bytes: %zu; raw-only ticks: %u; fused endpoints: %u\n", sizeof(FormalEskf),
                    fast_only, fused);
    }

    static void configured_profile()
    {
        namespace profile = formal_eskf::px4::profile;
        InsSessionTest test;
        for (unsigned i = 0; i < 8500U; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        auto & f = test.m_filter;
        expect(f.m_session.m_initialized && !f.m_session.m_fault && f.m_session.m_statistics.predictions > 0,
               "configured profile initializes and predicts on the stationary fixture");
        expect(f.lookup_magnetic_model({true, 47.397742, 8.545594,
                                        f.m_session.navigation_origin().projection.latitude_deg(),
                                        f.m_session.navigation_origin().projection.longitude_deg()})
                           .has_value() == profile::magnetic::use_model &&
                   f.m_session.m_magnetic_model.available() == profile::magnetic::use_model,
               "configured WMM enable controls lookup and the adopted geographic reference");
        expect(f.m_session.m_gravity_enabled == profile::gravity::enabled,
               "build exclusion takes precedence over the enabled gravity startup parameter");

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            expect(f.m_session.m_parameters.process_noise.specific_force_variance(axis) == ESKF_CFG_ACCEL_VARIANCE &&
                       f.m_session.m_parameters.process_noise.angular_rate_variance(axis) == ESKF_CFG_GYRO_VARIANCE,
                   "configured sampled IMU variances reach the production estimator");
            expect(f.m_session.m_bias_learning_result.bias_update.accelerometer[axis] ==
                           bool(ESKF_CFG_ACCEL_BIAS_LEARNING) &&
                       f.m_session.m_bias_learning_result.bias_update.gyroscope[axis] ==
                           bool(ESKF_CFG_GYRO_BIAS_LEARNING),
                   "stationary observable bias learning honors each build permission");
        }

        auto const & quality = f.m_session.m_gnss.quality_parameters;
        expect(quality.maximum_speed_accuracy == ESKF_CFG_GNSS_MAX_SACC &&
                   quality.minimum_health_time_us == std::uint64_t{ESKF_CFG_GNSS_HEALTH_MS} * 1000U &&
                   quality.enabled_checks.satellites == bool(ESKF_CFG_GNSS_CHECK_SATELLITES),
               "configured GNSS quality thresholds, duration and check mask reach the module");

        auto advance = [&](unsigned ticks)
        {
            for (unsigned i = 0; i < ticks; ++i)
            {
                test.m_sample.timestamp_sample += 4000U;
                test.tick();
            }
        };
        test.m_in_ground_effect = true;
        test.m_landed = test.m_at_rest = false;
        test.m_armed = true;
        advance(56);
        expect(f.m_session.m_ground_effect.state().active == profile::height::ground_effect_enabled,
               "production delayed flight context honors ground-effect build enable");

        f.publish_status(clock_us);
        estimator_status_flags_s ground_flags{};
        estimator_status_s ground_status{};
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &ground_flags);
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &ground_status);
        expect(ground_flags.cs_gnd_effect == profile::height::ground_effect_enabled &&
                   bool(ground_status.control_mode_flags & (1ULL << ground_status.CS_GND_EFFECT)) ==
                       ground_flags.cs_gnd_effect,
               "TC-PX4-BARO-GROUND-EFFECT-10: configured mode is independent of deadzone magnitude");

        test.m_baro_altitude -= 3.f;
        advance(60);
        auto const & baro = f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer);
        double const raw = baro.fusion.innovation(0);
        double const expected = profile::height::ground_effect_enabled
                                    ? std::max(raw - profile::height::ground_effect_deadzone_m, 0.)
                                    : raw;
        expect(!f.m_session.m_fault && raw > 0 && !baro.innovation_limited &&
                   baro.fusion.decision == formal_eskf::runtime::FusionDecision::fused &&
                   std::abs(baro.fusion_innovation - expected) < 1e-12,
               "production height correction applies the selected deadzone or leaves innovation unchanged");

        // Preserve timestamp monotonicity while exercising the configured aiding timeout.
        test.m_send_gps = false;
        auto const last_fusion = f.m_session.m_gnss.lifecycle.state().horizontal_position.last_fuse_time_us;
        auto const timeout = profile::gnss::timing.horizontal_timeout_us;
        expect(timeout <= 10000000U, "configuration smoke fixture requires a horizontal timeout of at most 10 s");

        if (timeout <= 10000000U)
        {
            advance(static_cast<unsigned>(timeout / 4000U) + 60U);
            expect(!f.m_session.m_fault && f.m_session.m_time_us - last_fusion > timeout &&
                       !f.m_session.m_gnss.lifecycle.state().horizontal_position.active,
                   "production horizontal aiding expires after the configured no-data interval");
        }
    }

    static void ground_effect_producer(bool gnss)
    {
        InsSessionTest test;
        test.m_send_gps = gnss;
        if (gnss)
            test.warmup();
        else
        {
            for (unsigned i = 0; i < 8500; ++i)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }

            expect(test.m_filter.m_session.initialized() && !test.m_filter.m_session.fault() &&
                       test.m_filter.m_session.height_aiding().reference() ==
                           FormalEskf::height_type::Source::barometer,
                   "relative barometer-only startup before actual producer composition");
        }

        test.m_send_land = false;
        test.m_armed = true;
        land_detector::MulticopterLandDetector detector;
        uORB::Publication<actuator_armed_s> armed_pub{ORB_ID(actuator_armed)};
        uORB::Publication<vehicle_acceleration_s> accel_pub{ORB_ID(vehicle_acceleration)};
        uORB::Publication<vehicle_thrust_setpoint_s> thrust_pub{ORB_ID(vehicle_thrust_setpoint)};
        uORB::Publication<vehicle_local_position_s> local_pub{ORB_ID(vehicle_local_position)};
        uORB::Publication<vehicle_control_mode_s> mode_pub{ORB_ID(vehicle_control_mode)};
        uORB::Publication<trajectory_setpoint_s> trajectory_pub{ORB_ID(trajectory_setpoint)};
        uORB::Publication<takeoff_status_s> takeoff_pub{ORB_ID(takeoff_status)};
        uORB::Subscription land_sub{ORB_ID(vehicle_land_detected)};

        struct Scenario
        {
            std::uint8_t takeoff;
            bool controlled, horizontal_valid, moving, distance_valid;
            float command, distance;
            bool requested;
        };

        // Expected truth table comes from the three pinned producer conditions,
        // not a second implementation used to compute expectations at runtime.
        Scenario const cases[]{{takeoff_status_s::TAKEOFF_STATE_RAMPUP, false, true, true, false, NAN, 0, true},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, true, true, false, false, 2.f, 0, true},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, false, true, false, false, NAN, 0, false},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, true, true, true, false, 2.f, 0, false},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, true, false, true, false, 2.f, 0, true},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, true, true, false, false, NAN, 0, false},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, false, true, true, true, NAN, .5f, true},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, false, true, true, true, NAN, 50.f, false},
                               {takeoff_status_s::TAKEOFF_STATE_FLIGHT, false, true, true, false, NAN, .5f, false}};
        for (auto const & scenario : cases)
        {
            for (unsigned tick = 0; tick < 60; ++tick)
            {
                test.m_sample.timestamp_sample += 4000;
                clock_us = test.m_sample.timestamp_sample;
                actuator_armed_s armed{};
                armed.timestamp = clock_us;
                armed.armed = true;
                armed_pub.publish(armed);
                vehicle_acceleration_s accel{};
                accel.timestamp = clock_us;
                accel.xyz[2] = -9.80665f;
                accel_pub.publish(accel);
                vehicle_thrust_setpoint_s thrust{};
                thrust.timestamp = clock_us;
                thrust.xyz[2] = -.8f;
                thrust_pub.publish(thrust);
                vehicle_local_position_s local{};
                local.timestamp = clock_us;
                local.v_z_valid = true;
                local.vz = 2.f;
                local.v_xy_valid = scenario.horizontal_valid;
                local.vx = scenario.moving ? 10.f : 0.f;
                local.dist_bottom_valid = scenario.distance_valid;
                local.dist_bottom = scenario.distance;
                local_pub.publish(local);
                vehicle_control_mode_s mode{};
                mode.timestamp = clock_us;
                mode.flag_control_climb_rate_enabled = scenario.controlled;
                mode_pub.publish(mode);
                trajectory_setpoint_s command{};
                command.timestamp = clock_us;
                command.velocity[2] = scenario.command;
                trajectory_pub.publish(command);
                takeoff_status_s takeoff{};
                takeoff.timestamp = clock_us;
                takeoff.takeoff_state = scenario.takeoff;
                takeoff_pub.publish(takeoff);
                detector.Run(); // Real pinned producer, private entry exposed only in this host fixture.
                vehicle_land_detected_s actual{};
                expect(land_sub.copy(&actual) && actual.in_ground_effect == scenario.requested && !actual.landed,
                       "TC-PX4-BARO-GROUND-EFFECT-01: real land-detector request and publication truth table");

                test.tick();
            }

            auto const & event = test.m_filter.m_session.ground_effect().event;
            expect(event.request == scenario.requested && event.in_air &&
                       (event.sources & formal_eskf::runtime::GroundEffectEvent::land_available) != 0,
                   "TC-PX4-BARO-GROUND-EFFECT-11: actual producer message reaches delayed policy through Run");
        }
        // The last negative event does not clear the ten-second hold. A dip is
        // corrected with zero residual while the real height covariance contracts.
        test.m_baro_altitude -= 3.f;
        for (unsigned i = 0; i < 60; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        auto const & baro = test.m_filter.m_session.height_aiding().session(FormalEskf::height_type::Source::barometer);
        expect(!test.m_filter.m_session.fault() && test.m_filter.m_session.ground_effect().active &&
                   baro.fusion.decision == formal_eskf::runtime::FusionDecision::fused &&
                   baro.fusion.innovation(0) > 1 && baro.fusion.innovation(0) < 4 && baro.fusion_innovation == 0,
               "TC-PX4-BARO-GROUND-EFFECT-11: real producer to admitted barometer correction");
    }

    enum class GroundBinding
    {
        land_air,
        land_ground,
        status_fresh,
        status_equal,
        status_stale,
        status_absent,
        status_future,
        land_future,
        land_fresh,
        land_equal,
        land_stale,
        land_absent,
        both_absent,
    };

    static void ground_effect_binding(GroundBinding binding)
    {
        using Event = formal_eskf::runtime::GroundEffectEvent;

        struct Scenario
        {
            GroundBinding binding;
            std::uint64_t land_age, status_age;
            bool armed, landed, fixed;
            bool air, wing, request, land_fresh, status_fresh;
        };

        constexpr auto absent = std::numeric_limits<std::uint64_t>::max();
        constexpr auto future = absent - 1;
        Scenario const cases[]{
            {GroundBinding::land_air, 0, 0, false, false, false, true, false, true, true, true},
            {GroundBinding::land_ground, 0, 0, true, true, false, false, false, true, true, true},
            {GroundBinding::status_fresh, 0, 2999999, true, false, true, true, true, true, true, true},
            {GroundBinding::status_equal, 0, 3000000, true, false, true, true, false, true, true, false},
            {GroundBinding::status_stale, 0, 3000001, true, false, true, true, false, true, true, false},
            {GroundBinding::status_absent, 0, absent, true, false, true, true, false, true, true, false},
            {GroundBinding::status_future, 0, future, true, false, true, true, false, true, true, false},
            {GroundBinding::land_future, future, 0, true, false, false, true, false, false, false, true},
            {GroundBinding::land_fresh, 2999999, 0, true, false, false, true, false, true, true, true},
            {GroundBinding::land_equal, 3000000, 0, true, false, false, true, false, false, false, true},
            {GroundBinding::land_stale, 3000001, 0, false, false, false, false, false, false, false, true},
            {GroundBinding::land_absent, absent, 0, true, false, true, true, true, false, false, true},
            {GroundBinding::both_absent, absent, absent, false, true, true, true, false, false, false, false},
        };
        for (auto const & scenario : cases)
        {
            if (scenario.binding != binding)
            {
                continue;
            }
            for (bool initially_active : {false, true})
            {
                InsSessionTest test;
                test.warmup();
                if (initially_active)
                {
                    test.m_armed = true;
                    test.m_landed = test.m_at_rest = false;
                    test.m_in_ground_effect = true;
                    for (unsigned i = 0; i < 60; ++i)
                    {
                        test.m_sample.timestamp_sample += 4000;
                        test.tick();
                    }

                    expect(test.m_filter.m_session.ground_effect().active,
                           "active hold prior for source-default boundaries");
                }

                test.m_send_land = test.m_send_status = false;
                for (unsigned i = 0; i < 3; ++i)
                {
                    test.m_sample.timestamp_sample += 4000;
                    test.tick();
                }

                auto & f = test.m_filter;
                auto const epoch = test.m_sample.timestamp_sample;
                f.m_land.timestamp = scenario.land_age == absent
                                         ? 0
                                         : (scenario.land_age == future ? epoch + 1 : epoch - scenario.land_age);
                f.m_land.landed = scenario.landed;
                f.m_land.in_ground_effect = true;
                f.m_vehicle_status.timestamp =
                    scenario.status_age == absent
                        ? 0
                        : (scenario.status_age == future ? epoch + 1 : epoch - scenario.status_age);
                f.m_vehicle_status.arming_state =
                    scenario.armed ? vehicle_status_s::ARMING_STATE_ARMED : vehicle_status_s::ARMING_STATE_DISARMED;
                f.m_vehicle_status.vehicle_type = scenario.fixed ? vehicle_status_s::VEHICLE_TYPE_FIXED_WING
                                                                 : vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
                f.receive_ground_effect({.land = true, .vehicle = true});
                for (unsigned i = 0; i < 56; ++i)
                {
                    test.m_sample.timestamp_sample += 4000;
                    test.tick();
                }

                auto const & state = f.m_session.ground_effect();
                auto const & e = state.event;
                expect(
                    e.processing_time_us() == epoch && e.time_us == epoch - 2000 && e.in_air == scenario.air &&
                        e.fixed_wing == scenario.wing && e.request == scenario.request &&
                        bool(e.sources & Event::land_available) == scenario.land_fresh &&
                        bool(e.sources & Event::vehicle_available) == scenario.status_fresh &&
                        state.active == (scenario.air && !scenario.wing && (scenario.request || initially_active)),
                    "TC-PX4-BARO-GROUND-EFFECT-02..07: defaults, precedence, raw-clock freshness and delayed adoption");
                expect(e.land_time_us == f.m_land.timestamp && e.vehicle_time_us == f.m_vehicle_status.timestamp,
                       "retain even stale/unavailable source provenance separately from protection defaults");
            }
        }
    }

    static void ground_effect_status_renewal()
    {
        InsSessionTest test;
        test.warmup();
        test.m_armed = true;
        test.m_landed = test.m_at_rest = false;
        test.m_in_ground_effect = true;
        auto advance = [&](unsigned count)
        {
            for (unsigned i = 0; i < count; ++i)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }
        };
        advance(60);
        test.m_send_land = false;
        auto const initial = test.m_filter.m_session.ground_effect().last_detection_us;
        advance(100);
        expect(test.m_filter.m_session.ground_effect().last_detection_us > initial,
               "TC-PX4-BARO-GROUND-EFFECT-06: new status update plus cached fresh positive land renews");

        advance(750);
        auto const expiry = test.m_filter.m_session.ground_effect().last_detection_us;
        advance(100);
        expect(test.m_filter.m_session.ground_effect().active &&
                   test.m_filter.m_session.ground_effect().last_detection_us == expiry,
               "expired land stops renewal but does not clear permitted hold");
    }

    static void ground_effect_in_run()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto advance = [&](unsigned ticks)
        {
            for (unsigned i = 0; i < ticks; ++i)
            {
                test.m_sample.timestamp_sample += 4000U;
                test.tick();
            }
        };
        test.m_in_ground_effect = true;
        advance(56);
        expect(!f.m_session.m_ground_effect.state().active, "ground-effect request cannot activate while landed");

        test.m_landed = test.m_at_rest = false;
        test.m_armed = true;
        std::uint64_t first_admitted = 0;
        auto admitted = f.m_session.m_ground_effect.counts().admitted;
        for (unsigned i = 1; i <= 56; ++i)
        {
            advance(1);
            if (first_admitted == 0 && f.m_session.m_ground_effect.counts().admitted > admitted)
            {
                first_admitted = test.m_sample.timestamp_sample;
            }

            expect(f.m_session.ground_effect().active ==
                       (first_admitted != 0 && f.m_session.fusion_time_us() >= first_admitted - 2000),
                   "first admitted request activates only when its frozen selection epoch reaches delayed filtering");
        }

        test.m_baro_altitude -= 3.f;
        advance(60);
        auto const & baro = f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer);
        expect(!f.m_session.m_fault && baro.fusion.decision == formal_eskf::runtime::FusionDecision::fused &&
                   baro.fusion.innovation(0) > 1. && baro.fusion.innovation(0) < 4. && baro.fusion_innovation == 0. &&
                   !baro.innovation_limited,
               "production Run applies the 4 m deadzone to a selected low barometric altitude");

        f.publish_status(clock_us);
        estimator_status_s status{};
        estimator_status_flags_s flags{};
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        expect(flags.cs_gnd_effect && (status.control_mode_flags & (1ULL << status.CS_GND_EFFECT)) != 0,
               "both PX4 status outputs report the active ground-effect protection");

        test.m_in_ground_effect = false;
        advance(56);
        auto const last_detection = f.m_session.m_ground_effect.state().last_detection_us;
        for (unsigned i = 0; i < 2500 && f.m_session.m_time_us - last_detection < 10000000U; ++i)
        {
            advance(1);
        }

        expect(f.m_session.m_ground_effect.state().active && f.m_session.m_time_us - last_detection == 10000000U,
               "negative requests do not clear the latch; exactly ten delayed seconds still held");

        advance(1);
        expect(!f.m_session.m_ground_effect.state().active,
               "ground-effect hold expires strictly after ten delayed seconds");

        test.m_in_ground_effect = true;
        advance(56);
        expect(f.m_session.m_ground_effect.state().active, "new positive request reactivates after expiry");

        test.m_fixed_wing = true;
        advance(56);
        expect(!f.m_session.m_ground_effect.state().active, "historical fixed-wing state disables protection");

        test.m_fixed_wing = false;
        test.m_in_ground_effect = false;
        advance(56);
        expect(!f.m_session.m_ground_effect.state().active,
               "cleared latch cannot reactivate from its old detection timestamp");

        test.m_in_ground_effect = true;
        advance(56);
        test.m_landed = true;
        advance(56);
        expect(!f.m_session.m_ground_effect.state().active && !f.m_session.m_fault,
               "landing clears protection at the delayed epoch");
    }

    static void module_memory()
    {
        using Session = FormalEskf::session_type;
        constexpr auto imu = sizeof(Session::imu_history_type);
        constexpr auto observations = sizeof(Session::observation_history_type);
        constexpr auto output = sizeof(Session::output_predictor_type);
        constexpr auto ground = sizeof(Session::m_ground_effect);
        constexpr auto histories = imu + observations + output + ground;
        auto const budget = formal_eskf::px4::profile::module_budget_bytes;
        std::printf("Module memory: object=%zu session=%zu budget=%zu bytes; "
                    "IMU=%zu observations=%zu output=%zu ground=%zu histories=%zu; stack reservation=%u bytes\n",
                    sizeof(FormalEskf), sizeof(Session), budget, imu, observations, output, ground, histories,
                    unsigned(formal_eskf::px4::profile::work_queue_stack_bytes));
        expect(sizeof(FormalEskf) <= budget, "complete object fits the explicit compiled profile allocation");
        if (formal_eskf::px4::profile::input_period_us == 4000)
        {
            expect(histories <= 64U * 1024U, "default-rate retained histories fit their separate development ceiling");
        }
    }

    static void ground_effect_admission()
    {
        InsSessionTest test;
        test.warmup();
        auto const watermark = test.m_filter.m_session.m_ground_effect.m_last_selection_us;
        test.m_send_land = test.m_send_status = false;
        for (unsigned i = 0; i < 64; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        auto & session = test.m_filter.m_session;
        auto & policy = session.m_ground_effect;
        expect(policy.entries() == 0 && policy.length() == 50 && watermark != 0 &&
                   policy.m_last_selection_us == watermark,
               "default 200 ms / 4 ms event history drains without forgetting its admission watermark");
        auto last_selection = policy.m_last_selection_us;
        auto admitted = policy.counts().admitted;
        auto rejected = policy.counts().rate_rejected;
        auto selected = policy.counts().selected;
        auto detection = session.ground_effect().last_detection_us;
        std::vector<std::uint64_t> pending;
        unsigned accepted = 0, limited = 0, consumed = 0;
        test.m_armed = true;
        test.m_landed = test.m_at_rest = false;
        test.m_in_ground_effect = true;
        for (unsigned i = 0; i < 300; ++i)
        {
            // A fixed 54-slot IMU ring retains 53 intervals of lag. The protection
            // ring has 50 active slots; use the pre-fusion pair, not last fusion.
            constexpr std::uint64_t lag = 53 * 4000, spacing = lag / 49;
            auto const processing = test.m_sample.timestamp_sample + 4000;
            auto const selection = processing - 2000;
            auto const horizon = processing - lag;
            bool const update = i % 11 != 0;
            test.m_send_land = test.m_send_status = update;
            if (update && selection - last_selection >= spacing)
            {
                pending.push_back(selection);
                last_selection = selection;
                ++admitted;
                ++accepted;
            }
            else if (update)
            {
                ++rejected;
                ++limited;
            }
            std::uint64_t chosen = 0;
            for (auto stamp : pending)
            {
                if (stamp <= horizon)
                {
                    chosen = stamp;
                }
            }
            if (chosen != 0)
            {
                pending.erase(
                    std::remove_if(pending.begin(), pending.end(), [&](auto stamp) { return stamp <= horizon; }),
                    pending.end());
                ++selected;
                ++consumed;
                detection = horizon;
            }
            test.m_sample.timestamp_sample = processing;
            test.tick();
            auto const & state = session.ground_effect();
            expect(!session.fault() && session.fusion_time_us() == horizon && policy.counts().admitted == admitted &&
                       policy.counts().rate_rejected == rejected && policy.counts().selected == selected &&
                       policy.entries() == pending.size() && state.last_detection_us == detection,
                   "actual Run admission/selection follows the independent integer event ledger across wrap");
            if (chosen != 0)
            {
                expect(state.event.time_us == chosen && state.event.half_period_us == 2000 &&
                           state.event.land_time_us == chosen + 2000 && state.event.vehicle_time_us == chosen + 2000 &&
                           state.event.sources == runtime::GroundEffectEvent::all_sources &&
                           state.adoption_time_us == horizon && state.active,
                       "selected event retains raw source times and one frozen shift, adopted at the delayed epoch");
            }
            auto const before = policy.counts();
            test.m_filter.Run();
            expect(policy.counts().admitted == before.admitted && policy.counts().rejected == before.rejected &&
                       policy.counts().selected == before.selected,
                   "a repeated callback cannot retry a rate-rejected source update or consume another event");
        }
        expect(accepted > 100 && limited > 100 && consumed > 100,
               "ledger reaches both rate outcomes and repeated backing-ring wrap with real consumed events");
    }

    static void ground_effect_quiet_restart()
    {
        {
            InsSessionTest test;
            test.warmup();
            test.m_armed = true;
            test.m_landed = test.m_at_rest = false;
            test.m_in_ground_effect = true;
            for (unsigned i = 0; i < 80; ++i)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }
            auto & f = test.m_filter;
            auto const before = f.m_session.ground_effect();
            auto const counts = f.m_session.m_ground_effect.counts();
            auto const horizon = f.m_session.fusion_time_us();
            expect(before.active && f.m_session.m_ground_effect.m_history.entries() > 0,
                   "replacement starts with an active hold and real pending events");
            for (unsigned i = 0; i < 120; ++i)
            {
                clock_us += 100000;
                f.Run();
                f.publish_status(clock_us);
            }
            auto const & after = f.m_session.ground_effect();
            expect(f.m_session.fusion_time_us() == horizon && after.active &&
                       after.last_detection_us == before.last_detection_us &&
                       after.evaluation_time_us == before.evaluation_time_us &&
                       f.m_session.m_ground_effect.counts().admitted == counts.admitted &&
                       f.m_session.m_ground_effect.counts().selected == counts.selected &&
                       !f.m_session.output_healthy(clock_us),
                   "wall time beyond the hold cannot renew or expire a frozen delayed policy; output still expires");
            estimator_status_flags_s flags{};
            estimator_status_s status{};
            orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
            orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
            expect(!flags.cs_gnd_effect && !(status.control_mode_flags & (1ULL << status.CS_GND_EFFECT)),
                   "both published mode flags withdraw despite the retained historical latch");
        }
        InsSessionTest replacement;
        auto const & session = replacement.m_filter.m_session;
        expect(!session.initialized() && !session.ground_effect().active &&
                   session.ground_effect().last_detection_us == 0 && session.m_ground_effect.m_history.entries() == 0 &&
                   session.m_ground_effect.counts().admitted == 0,
               "a fresh real module inherits neither old pending events nor the old active hold");
        replacement.m_send_land = replacement.m_send_status = false;
        replacement.m_sample.timestamp_sample += 4000;
        replacement.tick();
        expect(!session.ground_effect().active && session.m_ground_effect.counts().admitted == 0,
               "cached old publications cannot become a pre-seed positive protection event");
    }

    static void ground_effect_missing_context()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        test.m_in_ground_effect = true;
        test.m_armed = true;
        test.m_landed = test.m_at_rest = false;
        for (unsigned i = 0; i < 56; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        expect(f.m_session.m_ground_effect.state().active, "setup: known rotary-wing flight activates protection");

        test.m_send_status = test.m_send_land = false;
        for (unsigned i = 0; i < 56; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        auto const last_detection = f.m_session.m_ground_effect.state().last_detection_us;
        for (unsigned i = 0; i < 10; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        expect(f.m_session.m_ground_effect.state().active &&
                   f.m_session.m_ground_effect.state().last_detection_us == last_detection,
               "repeated context snapshots cannot renew detection without a new source message");

        for (unsigned i = 0; i < 805; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        expect(f.m_session.m_ground_effect.state().active && !f.m_session.m_fault &&
                   f.m_session.ground_effect().last_detection_us == last_detection,
               "no new source event: stale input cannot impose an extra three-second latch expiry");
    }

    static void delayed_pipeline()
    {
        InsSessionTest test;
        auto & f = test.m_filter;
        for (unsigned i = 0; i < 3000 && !f.m_session.m_initialized; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        expect(f.m_session.m_initialized && !f.m_session.m_fault && !f.m_session.m_output.ready(),
               "alignment seeds, but does not fabricate output history");

        auto const seed_time = f.m_session.m_time_us;
        for (unsigned i = 1; i <= 54; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
            expect(!f.m_session.m_fault && f.m_session.m_output.current().time_us == seed_time + i * 4000U,
                   "every real interval advances current output during warmup");
            expect(f.m_session.m_time_us == seed_time + (i == 54 ? 4000U : 0U) &&
                       f.m_session.m_statistics.predictions == (i == 54 ? 1U : 0U),
                   "exactly 54 real records admit the first delayed prediction");

            if (i < 54)
            {
                expect(!f.m_session.output_validity(clock_us).healthy, "warmup never grants valid current output");

                vehicle_local_position_s local{};
                orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
                expect(local.timestamp_sample == 0U, "warmup does not publish a current navigation estimate");
            }
        }

        expect(f.m_session.m_output.ready() && f.m_session.m_output.fusion_time_us() == f.m_session.m_time_us &&
                   f.m_session.m_imu_history.fusion_time_us() == f.m_session.m_time_us,
               "feedback acknowledges the exact main/output epoch");

        test.m_landed = test.m_at_rest = false;
        test.m_armed = true;
        for (unsigned i = 0; i < 54; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
            expect(!f.m_session.m_fault && f.m_session.m_output.current().time_us - f.m_session.m_time_us == 212000U,
                   "healthy steps maintain two horizons without skipped or duplicated prediction");
            expect(f.m_session.m_imu_context.land.known && f.m_session.m_imu_context.land.at_rest == (i < 53),
                   "future takeoff context never grants or removes historical rest permission");

            if (f.m_session.m_gnss.sample.time_us != 0)
            {
                expect(f.m_session.m_gnss.sample.time_us == f.m_session.m_gnss.input.sample.stamp.time_us - 2000U &&
                           !f.m_session.m_tilt_alignment.aligned() &&
                           f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::gnss).sample_time == 0,
                       "selected GNSS time is retained while unaligned startup defers navigation fusion");
            }
        }

        auto const fusion_time = f.m_session.m_time_us;
        auto const output_time = f.m_session.m_output.current().time_us;
        auto const predictions = f.m_session.m_statistics.predictions;
        clock_us += 100000U;
        f.Run();
        expect(f.m_session.m_time_us == fusion_time && f.m_session.m_output.current().time_us == output_time &&
                   f.m_session.m_statistics.predictions == predictions &&
                   !f.m_session.output_validity(clock_us).healthy,
               "backup expires output without advancing either timeline");
    }

    static void barometer_disabled()
    {
        InsSessionTest test;
        test.m_baro_altitude = std::numeric_limits<float>::quiet_NaN();
        test.m_baro_device = 0;
        test.warmup();
        auto const & session = test.m_filter.m_session;
        expect(!session.fault() && session.height_aiding().session(FormalEskf::height_type::Source::gnss).active &&
                   !session.height_aiding().session(FormalEskf::height_type::Source::barometer).active &&
                   session.statistics().baro_updates == 0 && session.height_aiding().barometer_warmup_samples() == 0 &&
                   session.m_observations.barometer_receipt().push_time_us == 0 && test.m_filter.m_baro.timestamp == 0,
               "disabled module has no air-data subscription/admission or startup dependency; GNSS height works");

        std::printf("Disabled barometer: session=%zu bytes, module=%zu bytes\n", sizeof(session),
                    sizeof(test.m_filter));
        test.snapshot("barometer_disabled");
    }

    static void barometric_receipt()
    {
        InsSessionTest test;
        test.warmup();
        auto & session = test.m_filter.m_session;
        auto const received = session.m_observations.barometer_receipt().push_time_us;
        test.m_baro_altitude = 11001.f;
        while (test.m_sample.timestamp_sample + 4000 < received + 400000)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        auto const source = FormalEskf::height_type::Source::barometer;
        auto const fused = session.height_aiding().session(source).fused_time;
        auto const resets = session.m_resets.height_count;
        expect(session.height_aiding().session(source).active &&
                   session.m_observations.barometer_receipt().push_time_us == received,
               "invalid uORB altitude cannot refresh receipt; source remains active just below expiry");

        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(!session.fault() && !session.height_aiding().session(source).active &&
                   session.height_aiding().session(source).fused_time == fused &&
                   session.m_resets.height_count == resets,
               "actual Run stops at latest-clock receipt equality without a fake fusion or height reset");

        test.snapshot("barometric_receipt");
    }

    static void barometric_input()
    {
        InsSessionTest test;
        test.m_baro_altitude = 538.f;
        test.warmup();
        auto & session = test.m_filter.m_session;
        auto const generation = session.m_observations.barometer_generation();
        auto const rejected = session.statistics().arrival_rejections;
        test.m_baro_altitude = 11001.f;
        ++test.m_baro_device;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(!session.fault() && session.statistics().arrival_rejections > rejected &&
                   session.m_observations.barometer_generation() == generation + 1,
               "Run rejects out-of-model altitude while retiring the changed source");

        test.m_baro_altitude = 538.f;
        // 1 s covers the 212 ms history plus 51 selected events at 12 ms cadence.
        for (unsigned i = 0; i < 250; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        auto const & sample = session.m_barometer.sample;
        expect(!session.fault() && sample.altitude_m == 538. && sample.stamp.source.device_id == test.m_baro_device &&
                   session.m_barometer.generation == generation + 1,
               "actual uORB ingress keeps supplied metres and new source metadata through delayed selection");

        auto const & barometer = session.height_aiding().session(FormalEskf::height_type::Source::barometer);
        expect(barometer.generation == generation + 1 && barometer.active,
               "changed source recovers through ordinary delayed warmup");

        auto const corrections = session.statistics().baro_updates;
        unsigned empty_ticks = 0;
        for (unsigned n = 0; n < 60; ++n)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            empty_ticks += session.m_barometer.time_us == 0;
            expect(!session.fault() &&
                       session.height_aiding().session(FormalEskf::height_type::Source::barometer).active,
                   "changed source stays active between its slower measurements");
        }

        expect(empty_ticks > 0 && session.statistics().baro_updates > corrections,
               "actual Run corrects after source recovery despite empty selection ticks");

        test.snapshot("barometric_input");
    }

    static void barometric_reference_change(bool gnss_reference)
    {
        InsSessionTest test;
        test.warmup();
        auto & session = test.m_filter.m_session;
        using Source = FormalEskf::height_type::Source;
        if (!gnss_reference)
        {
            test.m_send_gps = false;
            for (unsigned n = 0; n < 400; ++n)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }
        }

        auto const reference = gnss_reference ? Source::gnss : Source::barometer;
        expect(session.height_aiding().reference() == reference, "actual source loss selects the intended reference");

        auto const generation = session.m_observations.barometer_generation();
        auto const resets = session.resets().height_count;
        auto const offset = session.height_aiding().session(Source::barometer).bias.value;
        // Supplied air-data altitude changes without a source/calibration event, as after upstream QNH changes.
        // 320 ms flushes the 212 ms delay and includes several selected barometric measurements.
        for (float shift : {1.f, 0.f, 100.f, 0.f, -100.f, 0.f, -1.f, 0.f})
        {
            test.m_baro_altitude = 488.f + shift;
            auto const progress = session.statistics().baro_updates;
            bool observed = false;
            for (unsigned n = 0; n < 80; ++n)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
                observed |= session.m_barometer.time_us != 0 &&
                            session.m_barometer.sample.altitude_m == static_cast<double>(test.m_baro_altitude) &&
                            session.m_barometer.sample.stamp.source.calibration_count == 0;
            }

            auto const & barometer = session.height_aiding().session(Source::barometer);
            bool const inside_gate = std::abs(shift) <= 1.f;
            expect(!session.fault() && barometer.active && !barometer.fault &&
                       session.height_aiding().reference() == reference &&
                       session.m_observations.barometer_generation() == generation && observed &&
                       session.resets().height_count == resets,
                   "actual Run preserves supplied altitude and identity without a QNH-specific restart/reset");
            expect(inside_gate ? barometer.fusion.decision == formal_eskf::runtime::FusionDecision::fused &&
                                     session.statistics().baro_updates > progress
                               : barometer.fusion.decision == formal_eskf::runtime::FusionDecision::rejected,
                   "changed and reversed air-data height follows ordinary innovation gates");
            expect(gnss_reference || barometer.bias.value == offset, "barometer reference keeps its offset frozen");
        }

        test.snapshot("barometric_reference_change");
    }

    static void barometric_gnss_recovery()
    {
        InsSessionTest test;
        auto & session = test.m_filter.m_session;
        using Source = FormalEskf::height_type::Source;
        // A one-metre upward antenna lever arm, set through the production startup API.
        expect(session.configure_sensor_positions({{}, FormalEskf::vector3(0., 0., -1.)}), "configure antenna offset");

        test.warmup();
        test.m_send_gps = false;
        test.m_landed = test.m_at_rest = false;
        for (unsigned n = 0; n < 400; ++n)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        expect(!session.fault() && session.height_aiding().reference() == Source::barometer &&
                   !session.height_aiding().session(Source::gnss).active,
               "actual delayed GNSS loss falls back to barometer");

        auto const resets = session.resets().height_count;
        test.m_send_gps = true;
        test.m_gps_velocity_valid = false;
        test.m_gps_altitude = 610.;
        for (unsigned n = 0; n < 100; ++n)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        expect(!session.fault() && session.resets().height_count == resets &&
                   !session.height_aiding().session(Source::gnss).active,
               "first returning but unqualified height cannot reset the estimator");

        test.m_gps_velocity_valid = true;
        bool recovered = false;
        for (unsigned n = 0; n < 5000 && !session.fault() && !recovered; ++n)
        {
            test.m_gps_altitude = 488. + 0.25 * (n % 7);
            test.m_gps_vertical_accuracy = 2.f + static_cast<float>(n % 3);
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            recovered = session.resets().height_count != resets;
        }

        auto const & selected = session.m_gnss.input.sample;
        auto const & aid = session.height_aiding().session(Source::gnss);
        expect(!session.fault() && recovered && session.resets().height_count == std::uint8_t(resets + 1) &&
                   session.height_aiding().reference() == Source::gnss &&
                   aid.sample_time == session.m_gnss.input.time_us &&
                   selected.stamp.time_us < test.m_filter.m_gps.timestamp_sample &&
                   selected.altitude_msl_m != test.m_filter.m_gps.altitude_msl_m && selected.altitude_msl_m != 610.,
               "recovery consumes one qualified delayed sample, not the newest or first returning sample");

        // Independently project the selected antenna fix, then subtract its body lever arm.
        // The offset is < 2 m: curvature is below 1 micrometre; 10 micrometres covers
        // that and binary64 ECEF subtraction/inversion, not a physical GNSS accuracy claim.
        auto const & q = session.m_state.q_nb.coefficients();
        matrix::Dcm<double> const rotation(matrix::Quaternion<double>(q(0), q(1), q(2), q(3)));
        formal_eskf::geodesy::GeodeticPosition origin;
        expect(formal_eskf::succeeded(session.navigation_frame().geographic({}, origin)),
               "recover working origin for independent ECEF oracle");

        matrix::Vector3<double> const expected =
            oracle_ned(origin.latitude_deg, origin.longitude_deg) *
                (oracle_ecef(test.m_latitude_deg, test.m_longitude_deg, selected.altitude_msl_m + 47.) -
                 oracle_ecef(origin.latitude_deg, origin.longitude_deg, origin.height_ellipsoid_m)) -
            rotation * matrix::Vector3<double>(0., 0., -1.);
        double const sigma = selected.vertical_accuracy_m;
        double const variance = sigma * sigma;
        expect(std::abs(session.m_state.p_n(2) - expected(2)) < 1e-5 &&
                   std::abs(session.m_covariance(2, 2) - variance) < 1e-5,
               "selected IMU-point altitude and sample variance reach the actual geographic reset");

        vehicle_local_position_s local{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        expect(local.z_reset_counter == session.resets().height_count &&
                   local.delta_z == static_cast<float>(session.resets().height_delta),
               "the real height reset reaches the unchanged PX4 consumer report exactly once");

        test.snapshot("barometric_gnss_recovery");
    }

    enum class SeedInput
    {
        nonfinite,
        clipped,
        rotating,
        free_fall
    };

    static void staged_seed(SeedInput input)
    {
        InsSessionTest test;
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        auto const valid = test.m_sample;
        switch (input)
        {
        case SeedInput::nonfinite:
            test.m_sample.delta_velocity[0] = NAN;
            break;
        case SeedInput::clipped:
            test.m_sample.delta_velocity_clipping = vehicle_imu_s::CLIPPING_X;
            break;
        case SeedInput::rotating:
            test.m_sample.delta_angle[0] = .004f; // 1 rad/s exceeds the seed-motion limit.
            break;
        case SeedInput::free_fall:
            test.m_sample.delta_velocity[2] = 0.f;
            break;
        }
        auto & session = test.m_filter.m_session;
        for (unsigned step = 0; step < 10; ++step)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            auto const cap = session.capabilities(clock_us);
            expect(!session.initialized() && !session.fault() && !cap.attitude.available &&
                       !cap.horizontal_position.available && session.imu_history().entries() == 0,
                   "unqualified seed input defers startup without healthy output, history or a terminal fault");
        }
        auto const epoch = test.m_sample.timestamp_sample;
        test.m_sample = valid;
        test.m_sample.timestamp_sample = epoch;
        for (unsigned step = 0; step < profile_ticks(4000) && !session.initialized(); ++step)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
        }
        expect(session.initialized() && !session.fault() && session.statistics().predictions == 0 &&
                   !session.output_predictor().ready() && !session.tilt_alignment().aligned() &&
                   !session.capabilities(clock_us).heading.available && !session.navigation_frame().initialized(),
               "qualifying IMU alone seeds once; alignment, history and referenced heading remain separate");
        expect(session.m_covariance(0, 0) == .25 && session.m_covariance(3, 3) == .09 &&
                   session.m_covariance(6, 6) > .001 && session.m_covariance(9, 9) > 0,
               "real seed priors retain explicit position, velocity, tilt and bias uncertainty");
        auto const seed = session.m_seed_time_us;
        // Retain the default fixture window; gravity alone uses the normative
        // staged-ins development criterion, not an assumed ZUPT convergence time.
        for (unsigned step = 0; step < profile_ticks(ESKF_ZUPT ? 12000 : 60000); ++step)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
        }
        auto const cap = session.capabilities(clock_us);
        expect(!session.fault() && session.m_seed_time_us == seed &&
                   cap.attitude.available == bool(ESKF_CFG_GRAVITY_AIDING || ESKF_ZUPT) && !cap.heading.available &&
                   !cap.horizontal_position.available && !cap.global_position.available,
               "only available real refinement provides tilt service; seeding never fabricates navigation");
    }

    static void staged_order(bool barometer_first, bool velocity_only)
    {
        // Nonzero installation offsets must participate in the real first attachment.
        float const imu_x = .1f, gps_x = .4f, gps_y = -.4f, gps_z = .2f;
        expect(param_set_no_notification(param_find("FESKF_IMU_POS_X"), &imu_x) == 0 &&
                   param_set_no_notification(param_find("FESKF_GPS_POS_X"), &gps_x) == 0 &&
                   param_set_no_notification(param_find("FESKF_GPS_POS_Y"), &gps_y) == 0 &&
                   param_set_no_notification(param_find("FESKF_GPS_POS_Z"), &gps_z) == 0,
               "configure actual sensor lever arms before startup");
        if (velocity_only)
        {
            std::int32_t const mask = 4;
            expect(param_set_no_notification(param_find("FESKF_GPS_CTRL"), &mask) == 0,
                   "select real velocity-only GNSS controls");
        }
        InsSessionTest test;
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        test.m_magnetic_east = .15f;
        test.m_baro_altitude = 538.f;
        auto & session = test.m_filter.m_session;
        auto advance = [&](unsigned count)
        {
            for (unsigned step = 0; step < count; ++step)
            {
                test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
                test.tick();
            }
            expect(!session.fault(), "ordinary source acquisition keeps one healthy INS instance");
        };
        advance(profile_ticks(12000));
        auto const seed = session.m_seed_time_us;
        expect(session.capabilities(clock_us).attitude.available && !session.heading_aligned(),
               "begin with real tilt-only service and a relative yaw gauge");

        if (barometer_first)
        {
            test.m_send_barometer = true;
            advance(profile_ticks(4000));
            auto const cap = session.capabilities(clock_us);
            expect(cap.vertical_position.available && !cap.msl_altitude.available && !cap.heading.available,
                   "barometer alone supplies relative height, neither MSL nor heading");
            test.m_send_gps = true;
            advance(profile_ticks(16000));
            expect(session.gnss_state().quality_result.qualified && !session.navigation_frame().initialized(),
                   "qualified GNSS before heading cannot manufacture a geographic attachment");
            test.m_send_magnetic = true;
        }
        else
        {
            test.m_send_magnetic = true;
            advance(profile_ticks(4000));
            expect(session.capabilities(clock_us).heading.available && !session.navigation_frame().initialized(),
                   "magnetic reference alone supplies heading without a position anchor");
            test.m_send_barometer = true;
            advance(profile_ticks(4000));
            test.m_send_gps = true;
        }

        bool attached = false;
        for (unsigned step = 0; step < profile_ticks(24000); ++step)
        {
            auto const was_attached = session.navigation_frame().initialized();
            advance(1);
            if (!was_attached && session.navigation_frame().initialized())
            {
                attached = true;
                auto const & gps = session.gnss_state().input.sample;
                auto const antenna = oracle_ecef(gps.latitude_deg, gps.longitude_deg, gps.altitude_ellipsoid_m);
                auto const C_ne = oracle_ned(gps.latitude_deg, gps.longitude_deg);
                auto const & q = session.m_state.q_nb.coefficients();
                matrix::Dcm<double> const R{matrix::Quaternion<double>{q(0), q(1), q(2), q(3)}};
                matrix::Vector3<double> const lever{double(gps_x) - double(imu_x), double(gps_y), double(gps_z)};
                auto const expected = antenna - C_ne.transpose() * (R * lever);
                auto const & actual = session.navigation_frame().working().m_origin_e;
                expect((matrix::Vector3<double>{actual(0), actual(1), actual(2)} - expected).norm() < 1e-5 &&
                           session.m_height_datum.separation_m() == 47. &&
                           session.gnss_state().input.time_us <= session.fusion_time_us() &&
                           session.output_predictor().current().time_us > session.fusion_time_us(),
                       "first origin uses the lever-corrected IMU point with paired datum and distinct "
                       "source eligibility and main/output epochs");
            }
        }
        auto const cap = session.capabilities(clock_us);
        expect(session.m_seed_time_us == seed && cap.attitude.available && cap.heading.available &&
                   cap.horizontal_velocity.available && cap.vertical_position.available &&
                   session.gnss_state().corrections > 0,
               "source acquisition promotes only real supported capabilities without reseeding the INS");
        expect(velocity_only ? (!attached && !cap.geographic_attached && !cap.horizontal_position.available &&
                                !cap.global_position.available && session.navigation_frame().axes_known())
                             : (attached && cap.geographic_attached && cap.horizontal_position.available &&
                                cap.global_position.available),
               "velocity-only startup establishes directions, while enabled position attaches the actual geographic "
               "frame");
    }

    enum class MissingSource
    {
        gnss,
        magnetic,
        barometer,
        gnss_and_magnetic
    };

    static void staged_source_outage(MissingSource source)
    {
        InsSessionTest test;
        test.warmup();
        auto & session = test.m_filter.m_session;
        auto const seed = session.m_seed_time_us;
        auto const before = session.capabilities(clock_us);
        expect(before.horizontal_position.available && before.heading.available && before.vertical_position.available,
               "outage starts from genuine fused navigation");
        test.m_send_gps = source != MissingSource::gnss && source != MissingSource::gnss_and_magnetic;
        test.m_send_magnetic = source != MissingSource::magnetic && source != MissingSource::gnss_and_magnetic;
        test.m_send_barometer = source != MissingSource::barometer;
        auto advance = [&](unsigned count)
        {
            for (unsigned step = 0; step < count; ++step)
            {
                test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
                test.tick();
            }
        };
        advance(profile_ticks(12000));
        auto const lost = session.capabilities(clock_us);
        expect(!session.fault() && session.m_seed_time_us == seed && lost.attitude.available &&
                   lost.horizontal_position.available == test.m_send_gps &&
                   lost.heading.available == test.m_send_magnetic && lost.vertical_position.available,
               "source outage withdraws its capabilities but retains tilt and independently supported height");
        expect(session.height_aiding().session(FormalEskf::height_type::Source::barometer).active ==
                   test.m_send_barometer,
               "barometric lifecycle activity distinguishes missing barometer from GNSS-supported altitude");

        if (source == MissingSource::gnss_and_magnetic)
        {
            uORB::Subscription local_sub{ORB_ID(vehicle_local_position)};
            vehicle_local_position_s local{};
            auto const stationary = session.diagnostics(clock_us).zero_velocity.successes;
            test.m_send_magnetic = true;
            advance(profile_ticks(12000));

            auto const compass = session.capabilities(clock_us);
            expect(compass.attitude.available && compass.heading.available && compass.vertical_position.available &&
                       !compass.horizontal_position.available && !compass.horizontal_velocity.available &&
                       !compass.global_position.available,
                   "compass recovery restores heading and leaves unsupported navigation unavailable");
            expect(compass.horizontal_position.aiding_time_us == lost.horizontal_position.aiding_time_us &&
                       compass.horizontal_velocity.aiding_time_us == lost.horizontal_velocity.aiding_time_us,
                   "stationary corrections cannot refresh real GNSS clocks");
            expect((session.diagnostics(clock_us).zero_velocity.successes > stationary) == bool(ESKF_ZUPT),
                   "stationary correction activity matches the selected build during GNSS loss");
            expect(local_sub.update(&local) && local.timestamp_sample > lost.output_time_us &&
                       local.heading_good_for_control && local.z_valid && !local.xy_valid && !local.v_xy_valid,
                   "a fresh local output reports heading and height without horizontal navigation");
        }

        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = true;
        advance(profile_ticks(60000));
        auto const recovered = session.capabilities(clock_us);
        expect(!session.fault() && session.m_seed_time_us == seed && recovered.attitude.available &&
                   recovered.heading.available && recovered.horizontal_position.available &&
                   recovered.horizontal_velocity.available && recovered.global_position.available &&
                   recovered.vertical_position.available,
               "real source requalification and correction restore navigation in the original session");
        clock_us += 100000;
        test.m_filter.Run();
        auto const stopped = session.capabilities(clock_us);
        expect(!stopped.attitude.available && !stopped.heading.available && !stopped.horizontal_position.available &&
                   !stopped.vertical_position.available,
               "loss of required current IMU withdraws all dependent outputs even after aiding recovery");
    }

    static void startup()
    {
        InsSessionTest test;
        test.m_send_gps = false;
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(test.m_filter.m_session.initialized() && !test.m_filter.m_session.fault() &&
                   !test.m_filter.m_session.navigation_frame().initialized() &&
                   !test.m_filter.m_session.tilt_alignment().aligned(),
               "IMU seed requires no GNSS; seed alone is not qualified tilt or navigation");

        test.m_armed = true;
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(test.m_filter.m_session.initialized() && !test.m_filter.m_session.fault(),
               "arming context does not discard a running IMU seed");

        test.m_mag_device = 302U;
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(test.m_filter.m_session.initialized() && !test.m_filter.m_session.fault(),
               "magnetic source switch cannot require whole INS reinitialization");

        auto const previous = test.m_filter.m_session.imu_history().latest_time_us();
        test.m_sample.timestamp_sample += 4000U;
        test.m_sample.delta_velocity[0] = std::numeric_limits<float>::quiet_NaN();
        test.tick();
        expect(test.m_filter.m_session.fault() && test.m_filter.m_session.imu_history().latest_time_us() == previous,
               "non-finite required IMU after seeding latches a fault and preserves the last admitted epoch");

        test.snapshot("startup");
    }

    static void sensor_position_parameters()
    {
        InsSessionTest test;
        char const * const names[] = {"FESKF_IMU_POS_X", "FESKF_IMU_POS_Y", "FESKF_IMU_POS_Z",
                                      "FESKF_GPS_POS_X", "FESKF_GPS_POS_Y", "FESKF_GPS_POS_Z"};
        for (auto name : names)
        {
            auto const handle = param_find(name);
            float saved{};
            expect(param_get(handle, &saved) == 0, "sensor installation parameter exists");

            for (float value : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                                -std::numeric_limits<float>::infinity(), -10.01f, 10.01f})
            {
                param_set_no_notification(handle, &value);
                expect(!test.m_filter.init(), "invalid installation coordinate prevents startup");
            }

            for (float value : {-10.f, 10.f})
            {
                param_set_no_notification(handle, &value);
                expect(test.m_filter.init(), "installation bounds are inclusive");
            }

            param_set_no_notification(handle, &saved);
        }

        auto const imu = param_find("FESKF_IMU_POS_X");
        auto const gps = param_find("FESKF_GPS_POS_Z");
        float imu_saved{}, gps_saved{};
        param_get(imu, &imu_saved);
        param_get(gps, &gps_saved);
        float imu_value = 0.25f, gps_value = -0.5f;
        param_set_no_notification(imu, &imu_value);
        param_set_no_notification(gps, &gps_value);
        expect(test.m_filter.init() && test.m_filter.m_session.m_sensor_positions.imu_b(0) == 0.25 &&
                   test.m_filter.m_session.m_sensor_positions.gnss_b(2) == -0.5,
               "actual PX4 parameters bind metres in body FRD");

        test.warmup();
        float changed = 9.f;
        param_set_no_notification(imu, &changed);
        param_set_no_notification(gps, &changed);
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(!test.m_filter.m_session.m_fault && test.m_filter.m_session.m_sensor_positions.imu_b(0) == 0.25 &&
                   test.m_filter.m_session.m_sensor_positions.gnss_b(2) == -0.5,
               "live parameter updates cannot silently move the sensor or output point");

        param_set_no_notification(imu, &imu_saved);
        param_set_no_notification(gps, &gps_saved);
    }

    static void rotating_sensor_geometry()
    {
        for (double yaw : {0., 0.7, -1.2})
        {
            InsSessionTest test;
            test.prepare_navigation();
            auto & f = test.m_filter;
            f.m_session.m_sensor_positions.imu_b = FormalEskf::vector3(0.2, -0.1, 0.3);
            f.m_session.m_sensor_positions.gnss_b = FormalEskf::vector3(1., 0.4, -0.2);
            f.m_session.m_state.b_g = FormalEskf::vector3(0.01, -0.02, 0.03);
            f.m_gps.s_variance_m_s = 0.6f; // Above the unchanged 0.3 m/s receiver-noise floor.
            matrix::Euler<double> const angles(0.3, -0.4, yaw);
            matrix::Quaternion<double> const q(angles);
            matrix::Dcm<double> const R(angles);
            expect(formal_eskf::succeeded(FormalEskf::quaternion_type::from_coefficients(q(0), q(1), q(2), q(3), 1e-6,
                                                                                         f.m_session.m_state.q_nb)),
                   "rotating-rig attitude");

            // Independent rig oracle: differentiate point positions, without a cross product.
            double const dt = 1e-6;
            matrix::Vector3<double> const rotation_rate_n(0.6, -0.7, 2.);
            matrix::Dcm<double> const plus(matrix::Quaternion<double>(matrix::AxisAngle<double>(rotation_rate_n * dt)) *
                                           q);
            matrix::Dcm<double> const minus(
                matrix::Quaternion<double>(matrix::AxisAngle<double>(rotation_rate_n * -dt)) * q);
            matrix::Vector3<double> const imu_b(0.2, -0.1, 0.3), gps_b(1., 0.4, -0.2);
            matrix::Vector3<double> const imu_velocity = (plus * imu_b - minus * imu_b) / (2. * dt);
            matrix::Vector3<double> const gps_velocity = (plus * gps_b - minus * gps_b) / (2. * dt);
            matrix::Vector3<double> const imu_position =
                R * (imu_b - gps_b); // Geographic origin is the first antenna fix.
            matrix::Vector3<double> const rate = R.transpose() * rotation_rate_n;
            expect(std::abs(gps_velocity(2) - imu_velocity(2)) > 0.01,
                   "rig exercises vertical rotational velocity as well as horizontal motion");

            FormalEskf::imu_type imu;
            imu.angular_rate_b = FormalEskf::vector3(rate(0), rate(1), rate(2)) + f.m_session.m_state.b_g;
            f.m_gps.vel_n_m_s = static_cast<float>(gps_velocity(0));
            f.m_gps.vel_e_m_s = static_cast<float>(gps_velocity(1));
            f.m_gps.vel_d_m_s = static_cast<float>(gps_velocity(2));
            f.m_session.m_state.p_n = {};
            f.m_session.m_state.v_n = {};
            clock_us += 20000U;
            f.m_session.m_time_us = clock_us;
            f.m_gps.timestamp_sample = clock_us;
            f.m_session.m_gnss.sample = {clock_us, formal_eskf::runtime::GnssQualityDecision::accepted};
            test.select_navigation_inputs();
            auto const raw = f.m_session.m_gnss.input.sample.velocity_n;
            auto const observation = f.m_session.gnss_velocity_observation(imu);
            auto const expected_variance = double(f.m_gps.s_variance_m_s) * double(f.m_gps.s_variance_m_s);
            expect(observation.variances(0) == expected_variance &&
                       same_bits(raw, f.m_session.m_gnss.input.sample.velocity_n),
                   "compensation preserves raw receiver data and its existing noise policy");

            f.m_session.fuse_gps(imu);
            f.update_innovations();
            f.m_session.fuse_height(test.navigation_receipt());
            f.update_innovations();
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                expect(!f.m_session.m_fault && std::abs(f.m_session.m_state.p_n(axis) - imu_position(axis)) < 2e-7 &&
                           std::abs(f.m_session.m_state.v_n(axis) - imu_velocity(axis)) < 2e-7,
                       "qualified GNSS horizontal/height/velocity resets consume compensated observations");
            }

            auto const corrections = f.m_session.m_gnss.corrections;
            clock_us += 20000U;
            f.m_session.m_time_us = clock_us;
            f.m_gps.timestamp_sample = clock_us;
            f.m_session.m_gnss.sample.time_us = clock_us;
            test.select_navigation_inputs();
            f.m_session.fuse_gps(imu);
            f.update_innovations();
            f.m_session.fuse_height(test.navigation_receipt());
            f.update_innovations();
            expect(!f.m_session.m_fault && f.m_session.m_gnss.corrections == corrections + 3U &&
                       formal_eskf::linalg::norm(f.m_session.m_gnss.velocity_test_ratios) < 1e-12 &&
                       f.m_session.m_gnss.position_test_ratio < 1e-12,
                   "normal velocity, horizontal and height corrections accept the compensated rotating rig");

            f.m_session.m_sensor_positions.gnss_b = f.m_session.m_sensor_positions.imu_b;
            expect(formal_eskf::linalg::squared_norm(f.m_session.gnss_position_offset()) == 0. &&
                       formal_eskf::linalg::squared_norm(f.m_session.gnss_velocity_offset(imu)) == 0.,
                   "coincident IMU and antenna need no GNSS compensation, even away from the body origin");
        }
    }

    static void body_reference_output()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        f.m_session.m_sensor_positions.imu_b = FormalEskf::vector3(0.3, -0.2, 0.1);
        f.m_session.m_sensor_positions.gnss_b = f.m_session.m_sensor_positions.imu_b;
        test.m_sample.delta_angle[0] = 0.2f * 0.004f;
        test.m_sample.delta_angle[1] = -0.3f * 0.004f;
        test.m_sample.delta_angle[2] = 0.4f * 0.004f;
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        auto const current = f.m_session.m_output.current();
        expect(current.time_us > f.m_session.m_time_us &&
                   formal_eskf::linalg::norm(current.q_nb.coefficients() - f.m_session.m_state.q_nb.coefficients()) >
                       1e-5,
               "body output oracle uses a genuinely different current attitude from the delayed filter");

        auto const & c = current.q_nb.coefficients();
        matrix::Quaternion<double> const q(c(0), c(1), c(2), c(3));
        matrix::Dcm<double> const R(q);
        matrix::Vector3<double> const imu_b(0.3, -0.2, 0.1);
        auto const & rate = f.m_session.m_output.angular_rate_b();
        double const dt = 1e-6;
        matrix::Vector3<double> const angle(rate(0) * dt, rate(1) * dt, rate(2) * dt);
        matrix::Dcm<double> const plus(q * matrix::Quaternion<double>(matrix::AxisAngle<double>(angle)));
        matrix::Dcm<double> const minus(q * matrix::Quaternion<double>(matrix::AxisAngle<double>(-angle)));
        matrix::Vector3<double> const position_offset = R * imu_b;
        matrix::Vector3<double> const velocity_offset = (plus * imu_b - minus * imu_b) / (2. * dt);
        f.m_last_output = current.time_us - 10000U;
        f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
        vehicle_local_position_s local{};
        vehicle_global_position_s global{};
        vehicle_odometry_s odometry{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
        orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
        auto const body = f.m_session.body_output();
        auto const origin_basis = oracle_ned(47.397742, 8.545594);
        auto const point_basis = oracle_ned(body.geographic.latitude_deg, body.geographic.longitude_deg);
        matrix::Vector3<double> const body_position(current.p_n(0) - position_offset(0),
                                                    current.p_n(1) - position_offset(1),
                                                    current.p_n(2) - position_offset(2));
        auto const expected_ecef = oracle_ecef(47.397742, 8.545594, 535.) + origin_basis.transpose() * body_position;
        auto const actual_ecef = oracle_ecef(body.geographic.latitude_deg, body.geographic.longitude_deg,
                                             body.geographic.height_ellipsoid_m);
        matrix::Vector3<double> const body_velocity(current.v_n(0) - velocity_offset(0),
                                                    current.v_n(1) - velocity_offset(1),
                                                    current.v_n(2) - velocity_offset(2));
        matrix::Vector3<double> const expected_velocity = point_basis * origin_basis.transpose() * body_velocity;
        expect((actual_ecef - expected_ecef).norm() < 2e-7,
               "published body geographic point agrees with independent ECEF forward geometry");

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            expect(std::abs(body.velocity_n(axis) - expected_velocity(axis)) < 1e-9 &&
                       odometry.position[axis] == float(body.position_n(axis)) &&
                       odometry.velocity[axis] == float(body.velocity_n(axis)),
                   "current body velocity agrees with the rotating-point derivative in geographic NED");
            expect(odometry.position_variance[axis] == float(f.m_session.navigation_variance(0)(axis)),
                   "publication consumes the separately tested delayed geographic covariance proxy");
        }

        expect(local.x == odometry.position[0] && local.y == odometry.position[1] && local.z == odometry.position[2] &&
                   local.vx == odometry.velocity[0] && local.vy == odometry.velocity[1] &&
                   local.vz == odometry.velocity[2] && local.z_deriv == local.vz &&
                   global.alt == float(f.m_session.m_origin.altitude_msl_m - body.position_n(2)) &&
                   global.alt_ellipsoid == float(body.geographic.height_ellipsoid_m) &&
                   same_bits(current.p_n, f.m_session.m_output.current().p_n) &&
                   same_bits(current.v_n, f.m_session.m_output.current().v_n),
               "local/global/odometry share one body point without moving the retained IMU state");

        FormalEskf::quaternion_type yaw_delta;
        expect(formal_eskf::succeeded(formal_eskf::so3::exp(FormalEskf::vector3(0., 0., 0.7), 1e-6, yaw_delta)),
               "heading reset setup");

        auto const positions = f.m_session.m_resets.position_count;
        auto const velocities = f.m_session.m_resets.velocity_count;
        auto const heights = f.m_session.m_resets.height_count;
        auto const vertical = f.m_session.m_resets.vertical_velocity_count;
        // A prior translation in the same delayed step must not be hidden by the heading reset.
        auto const translation = FormalEskf::vector2_type::from_row_major({0.1, -0.2});
        auto const velocity = FormalEskf::vector3(-0.3, 0.4, 0.5);
        f.m_session.m_resets.record_position(f.m_session.m_time_us, translation);
        f.m_session.m_resets.record_velocity(f.m_session.m_time_us, velocity);
        f.m_session.m_resets.record_height(f.m_session.m_time_us, 0.6, 1);
        f.m_session.m_resets.record_vertical_velocity(f.m_session.m_time_us, velocity(2));
        expect(f.m_session.reset_output(yaw_delta, {}, {}), "attitude reset transforms output history");

        auto const after = f.m_session.body_output();
        auto const quaternion_delta = after.q_nb * body.q_nb.inverse();
        expect(formal_eskf::linalg::max_abs(f.m_session.m_resets.attitude_delta.coefficients() -
                                            quaternion_delta.coefficients()) < 1e-12,
               "reported quaternion reset uses consumer geographic axes");

        auto const dp = after.position_n - body.position_n;
        auto const dv = after.velocity_n - body.velocity_n;
        expect(f.m_session.m_resets.position_count == std::uint8_t(positions + 2U) &&
                   f.m_session.m_resets.velocity_count == std::uint8_t(velocities + 2U) &&
                   f.m_session.m_resets.height_count == std::uint8_t(heights + 2U) &&
                   f.m_session.m_resets.vertical_velocity_count == std::uint8_t(vertical + 2U) &&
                   std::abs(f.m_session.m_resets.position_delta(0) - translation(0) - dp(0)) < 1e-12 &&
                   std::abs(f.m_session.m_resets.velocity_delta(1) - velocity(1) - dv(1)) < 1e-12 &&
                   std::abs(f.m_session.m_resets.height_delta - 0.6 - dp(2)) < 1e-12 &&
                   std::abs(f.m_session.m_resets.vertical_velocity_delta - velocity(2) - dv(2)) < 1e-12,
               "heading-induced body point changes accumulate with same-step translation reset notifications");

        auto const count = f.m_session.m_resets.attitude_count;
        expect(f.m_session.reset_output(yaw_delta.inverse(), {}, {}, {.attitude = true}),
               "second same-tick attitude reset");

        auto const combined = f.m_session.body_output().q_nb * body.q_nb.inverse();
        expect(f.m_session.m_resets.attitude_count == std::uint8_t(count + 1) &&
                   formal_eskf::linalg::max_abs(f.m_session.m_resets.attitude_delta.coefficients() -
                                                combined.coefficients()) < 1e-12,
               "same-tick quaternion notifications compose instead of discarding the first reset");
    }

    enum class CapabilityCase
    {
        all_aiding,
        height_only,
        horizontal_only,
        velocity_without_height,
        source_changed,
        no_aiding,
        no_tilt,
        stale,
        fault
    };

    static void confidence_capabilities(CapabilityCase scenario)
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        bool horizontal = true, horizontal_velocity = true, height = true, vertical_velocity = true, attitude = true;
        if (scenario == CapabilityCase::height_only || scenario == CapabilityCase::no_aiding)
        {
            f.m_session.m_gnss.lifecycle.reset();
            horizontal = horizontal_velocity = false;
            vertical_velocity = scenario == CapabilityCase::height_only;
        }

        if (scenario == CapabilityCase::horizontal_only || scenario == CapabilityCase::velocity_without_height ||
            scenario == CapabilityCase::no_aiding)
        {
            f.m_session.m_height_aiding =
                FormalEskf::height_type{formal_eskf::px4::profile::height_parameters<FormalEskf::height_type>()};
            f.m_height_ratios = {};
            height = false;
            vertical_velocity = scenario == CapabilityCase::velocity_without_height;
        }

        if (scenario == CapabilityCase::horizontal_only)
        {
            horizontal_velocity = vertical_velocity = false;
            using Fusion = formal_eskf::runtime::GnssFusion;
            f.m_session.m_gnss.lifecycle.reset();
            Fusion::Conditions conditions;
            conditions.horizontal_position = {true, true, true};
            expect(formal_eskf::succeeded(f.m_session.m_gnss.lifecycle.update(
                       f.m_session.m_time_us, conditions, formal_eskf::px4::profile::gnss::timing,
                       {f.m_session.m_time_us, formal_eskf::runtime::GnssQualityDecision::accepted})),
                   "position-only lifecycle setup");
            expect(formal_eskf::succeeded(f.m_session.m_gnss.lifecycle.record_fusion(
                       Fusion::Group::horizontal_position, f.m_session.m_time_us,
                       formal_eskf::runtime::FusionDecision::fused)),
                   "position-only successful progress");
        }

        if (scenario == CapabilityCase::source_changed)
        {
            ++f.m_session.m_gnss.generation; // Delayed source no longer matches the selected receiver generation.
            horizontal = horizontal_velocity = vertical_velocity = false;
            height = f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).active;
            // A previously initialized vertical velocity retains independent
            // height/dynamics support through a GNSS source change.
            vertical_velocity = height;
        }

        if (scenario == CapabilityCase::no_tilt)
        {
            f.m_session.m_tilt_alignment = {};
            horizontal = horizontal_velocity = height = vertical_velocity = attitude = false;
        }

        if (scenario == CapabilityCase::stale || scenario == CapabilityCase::fault)
        {
            f.m_session.m_fault = scenario == CapabilityCase::fault;
            clock_us += scenario == CapabilityCase::stale ? 100000U : 0U;
            horizontal = horizontal_velocity = height = vertical_velocity = attitude = false;
        }

        f.publish_status(clock_us);
        estimator_status_s status{};
        estimator_status_flags_s flags{};
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        const unsigned capabilities = unsigned(attitude) | (unsigned(horizontal_velocity) << 1) |
                                      (unsigned(vertical_velocity) << 2) | (unsigned(horizontal) << 3) |
                                      (unsigned(horizontal) << 4) | (unsigned(height) << 5);
        expect((status.solution_status_flags & 0x3fU) == capabilities,
               "solution bits independently describe attitude, horizontal, height and vertical velocity");

        if (!attitude)
        {
            expect(!status.pre_flt_fail_innov_heading, "missing attitude is reported through its producer freshness, "
                                                       "not a fabricated heading innovation failure");
        }

        expect(status.filter_fault_flags == 0 && !flags.fs_bad_acc_vertical && !flags.fs_bad_acc_clipping,
               "a generic fault or unavailable aiding is not an accelerometer fault");
        expect(flags.cs_inertial_dead_reckoning == !horizontal,
               "source changes and horizontal loss cannot report fresh horizontal aiding");

        if (scenario != CapabilityCase::stale && scenario != CapabilityCase::fault)
        {
            f.m_session.m_covariance(0, 0) = 9.;
            f.m_session.m_covariance(1, 1) = 16.;
            f.m_session.m_covariance(3, 3) = 36.;
            f.m_session.m_covariance(4, 4) = 64.;
            f.m_last_output = f.m_session.m_output.current().time_us - 10000U;
            f.publish({});
            vehicle_local_position_s local{};
            vehicle_odometry_s odometry{};
            vehicle_global_position_s global{};
            orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
            orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
            orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
            expect(global.alt_valid == height, "global altitude validity requires height progress, not velocity alone");
            expect(local.xy_valid == horizontal && local.v_xy_valid == horizontal_velocity &&
                       local.z_valid == (vertical_velocity || height) &&
                       local.v_z_valid == (vertical_velocity || height) && local.dead_reckoning == !horizontal,
                   "local validity agrees with the solution capabilities");
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                bool const position_available = axis == 2 ? height : horizontal;
                bool const velocity_available = axis == 2 ? vertical_velocity : horizontal_velocity;
                expect((position_available ? std::isfinite(odometry.position[axis])
                                           : std::isnan(odometry.position[axis])) &&
                           (position_available ? std::isfinite(odometry.position_variance[axis])
                                               : std::isnan(odometry.position_variance[axis])) &&
                           (velocity_available ? std::isfinite(odometry.velocity[axis])
                                               : std::isnan(odometry.velocity[axis])) &&
                           (velocity_available ? std::isfinite(odometry.velocity_variance[axis])
                                               : std::isnan(odometry.velocity_variance[axis])) &&
                           (attitude ? std::isfinite(odometry.orientation_variance[axis])
                                     : std::isnan(odometry.orientation_variance[axis])),
                       "unavailable odometry components carry NaNs independently of local compatibility flags");
            }
            expect((attitude ? std::isfinite(odometry.q[0]) : std::isnan(odometry.q[0])),
                   "unavailable attitude is not an identity quaternion");
            expect(local.eph == 5.f && local.evh == 10.f && odometry.quality == 0,
                   "horizontal confidence uses both axes; odometry does not invent a percentage score");
        }
    }

    static void reset_bias_monitors(FormalEskf::session_type & session)
    {
        auto const source = session.imu_history().source();
        session.m_accelerometer_stability.reset(source.accelerometer_id, source.accelerometer_calibration);
        session.m_gyroscope_stability.reset(source.gyroscope_id, source.gyroscope_calibration);
    }

    static void qualify_bias_monitors(FormalEskf::session_type & session)
    {
        using Monitor = FormalEskf::session_type::bias_stability_type;
        Monitor::Conditions c{true, true, true, false, false, false, {true, true, true}};
        auto const variance = FormalEskf::vector3(.0001, .0001, .0001);
        reset_bias_monitors(session);
        auto const lag = session.imu_history().latest_time_us() - session.fusion_time_us();
        for (auto time : {clock_us - 10'000'002, clock_us - 1})
        {
            expect(session.m_accelerometer_stability.update(time - lag - 1, time, {}, variance, .4, c) &&
                       session.m_gyroscope_stability.update(time - lag - 1, time, {}, variance, .15, c),
                   "explicit previously qualified monitor precondition for publication test");
        }
        expect(session.accelerometer_stability().stable && session.gyroscope_stability().stable,
               "publication fixture begins with qualified records");
    }

    static void bias_confidence()
    {
        InsSessionTest test;
        test.warmup();
        // Exercise publication with qualified records even in a disabled build.
        qualify_bias_monitors(test.m_filter.m_session);
        check_bias_confidence(test, true);
        reset_bias_monitors(test.m_filter.m_session);
        check_bias_confidence(test, false);
    }

    static void check_bias_confidence(InsSessionTest & test, bool qualified)
    {
        auto & f = test.m_filter;
        constexpr bool accel_enabled = ESKF_CFG_ACCEL_BIAS_LEARNING;
        constexpr bool gyro_enabled = ESKF_CFG_GYRO_BIAS_LEARNING;
        expect(f.m_session.accelerometer_stability().stable == qualified &&
                   f.m_session.gyroscope_stability().stable == qualified,
               "independent stability precondition for bias validity boundaries");
        f.m_session.m_state.b_a(0) = .125;
        f.m_session.m_state.b_g(2) = -.03125;

        struct Case
        {
            float variance[3];
            bool valid;
        };

        for (auto const & sample :
             {Case{{0.f, 0.f, 0.f}, false}, Case{{std::nextafter(0.1f, 0.f), 0.f, 0.f}, true},
              Case{{0.1f, 0.f, 0.f}, true}, Case{{std::nextafter(0.1f, INFINITY), 0.f, 0.f}, false},
              Case{{0.05f, 0.05f, 0.05f}, true}, Case{{0.06f, 0.06f, 0.06f}, false}, Case{{-0.01f, 0.01f, 0.f}, false},
              Case{{NAN, 0.f, 0.f}, false}, Case{{INFINITY, 0.f, 0.f}, false}})
        {
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                f.m_session.m_covariance(9 + axis, 9 + axis) = sample.variance[axis];
                f.m_session.m_covariance(12 + axis, 12 + axis) = sample.variance[axis];
            }

            auto const before = f.m_session.m_covariance;
            f.m_session.m_bias_learning_result.bias_update = {{false, false, false}, {false, false, false}};
            f.publish_sensor_bias(clock_us, true);
            estimator_sensor_bias_s bias{};
            expect(orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &bias) == 0 &&
                       bias.accel_device_id != 0 && bias.gyro_device_id != 0 && bias.accel_bias[0] == .125f &&
                       bias.gyro_bias[2] == -.03125f,
                   "stored bias estimates remain visible even when learning is disabled");
            expect(bias.accel_bias_valid == (accel_enabled && sample.valid) &&
                       bias.gyro_bias_valid == (gyro_enabled && sample.valid) &&
                       bias.accel_bias_stable == (accel_enabled && qualified) &&
                       bias.gyro_bias_stable == (gyro_enabled && qualified) && !bias.mag_bias_valid &&
                       same_bits(before, f.m_session.m_covariance),
                   "build permissions gate bias validity and stability independently of temporary inhibition");

            f.publish_sensor_bias(clock_us, false);
            expect(orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &bias) == 0 && !bias.accel_bias_valid &&
                       !bias.gyro_bias_valid && !bias.accel_bias_stable && !bias.gyro_bias_stable,
                   "unhealthy output revokes validity and stability for both sensors");
        }
    }

    // TC-R-ZUPT-05: real land context, session correction and output flags.
    static void zero_velocity()
    {
        InsSessionTest test;
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        bool initial_variance = false, aligned_variance = false;
        for (unsigned i = 0; i < 2000; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            auto const z = test.m_filter.m_session.diagnostics(clock_us).zero_velocity;
            if (z.fused)
            {
                initial_variance |= z.variance == .000001;
                aligned_variance |= z.variance == .04;
            }
        }
        auto & session = test.m_filter.m_session;
        auto const d = session.diagnostics(clock_us);
        expect(d.zero_velocity_enabled == bool(ESKF_ZUPT) && !session.fault(),
               "packaged ZUPT selection reaches runtime");
        expect(!ESKF_ZUPT || (initial_variance && aligned_variance && d.zero_velocity.successes > 0),
               "actual PX4 startup/context reaches both ZUPT uncertainty branches");
        expect(ESKF_ZUPT || d.zero_velocity.attempts == 0, "disabled package performs no stationary corrections");
        estimator_status_flags_s flags{};
        expect(orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags) == 0, "actual status publication");
        expect(!flags.cs_gnss_pos && !flags.cs_gnss_vel && !flags.cs_gps_hgt,
               "stationary correction is never published as GNSS aiding");
        test.m_at_rest = false; // Landed remains true: landed alone must not continue ZUPT.
        for (unsigned i = 0; i < 100; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        auto const stopped = session.diagnostics(clock_us).zero_velocity;
        expect(!stopped.attempted && !stopped.sample.at_rest,
               "actual delayed at_rest=false stops stationary corrections");
    }

    // TC-R-BIAS-STABILITY-04: actual publication ordering and pinned external calibration consumer.
    static void bias_stability()
    {
        InsSessionTest test;
        test.warmup();
        auto & module = test.m_filter;
        auto & session = module.m_session;

        qualify_bias_monitors(session);
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            session.m_covariance(9 + axis, 9 + axis) = .04;
            session.m_covariance(12 + axis, 12 + axis) = .04;
        }
        module.m_last_status = 0;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        estimator_sensor_bias_s wire{};
        expect(orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &wire) == 0 && wire.accel_bias_stable &&
                   wire.gyro_bias_stable && !session.accelerometer_stability().stable &&
                   !session.gyroscope_stability().stable && wire.timestamp_sample == session.fusion_time_us(),
               "actual Run publishes retained stable before evaluating the new unqualified covariance");
        module.m_last_status = 0;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &wire);
        expect(!wire.accel_bias_stable && !wire.gyro_bias_stable, "next publication carries new qualification");
        auto const evaluation = session.accelerometer_stability().evaluation_us;
        module.Run();
        expect(session.accelerometer_stability().evaluation_us == evaluation,
               "watchdog reporting earns no monitor evaluation");

        // Consumer predicates are executed in upstream VehicleIMU, not copied into a local mock.
        sensors::VehicleIMU consumer(0, 0, 0, ::px4::wq_configurations::INS0);
        consumer._accel_calibration.set_device_id(wire.accel_device_id);
        consumer._gyro_calibration.set_device_id(wire.gyro_device_id);
        for (unsigned mask = 0; mask < 16; ++mask)
        {
            consumer._accel_learned_calibration[0] = {};
            consumer._gyro_learned_calibration[0] = {};
            wire.timestamp = clock_us - ((mask & 4) ? 999999 : 1000000);
            wire.timestamp_sample = 1; // Consumer freshness is publication time, not delayed estimate age.
            wire.accel_bias_valid = wire.gyro_bias_valid = (mask & 1) != 0;
            wire.accel_bias_stable = wire.gyro_bias_stable = (mask & 2) != 0;
            wire.accel_device_id = (mask & 8) ? test.m_sample.accel_device_id : 0;
            wire.gyro_device_id = (mask & 8) ? test.m_sample.gyro_device_id : 999;
            wire.accel_bias[0] = .125f;
            wire.gyro_bias[0] = .03125f;
            expect(module.m_bias_pub.publish(wire), "test candidate publication");
            consumer.SensorCalibrationUpdate();
            expect(consumer._accel_learned_calibration[0].valid == (mask == 15) &&
                       consumer._gyro_learned_calibration[0].valid == (mask == 15),
                   "actual VehicleIMU requires both flags, age below one second and matching nonzero ID");
        }
        wire.accel_bias_stable = wire.gyro_bias_stable = false;
        expect(module.m_bias_pub.publish(wire), "later unstable publication");
        consumer.SensorCalibrationUpdate();
        expect(consumer._accel_learned_calibration[0].valid && consumer._gyro_learned_calibration[0].valid,
               "later false flag does not revoke an existing consumer candidate");

        // Run uses its external option; it must neither adopt nor save while disabled.
        (void)consumer.ParametersUpdate(true);
        consumer._accel_learned_calibration[0] = {};
        consumer._gyro_learned_calibration[0] = {};
        consumer._accel_cal_available = consumer._gyro_cal_available = false;
        consumer._param_sens_imu_autocal.set(false);
        consumer._armed = true;
        consumer._in_flight_calibration_check_timestamp_last = 0;
        wire.timestamp = clock_us;
        wire.accel_bias_stable = wire.gyro_bias_stable = true;
        expect(module.m_bias_pub.publish(wire), "fresh valid candidate for disabled consumer");
        consumer.Run();
        expect(!consumer._accel_learned_calibration[0].valid && !consumer._gyro_learned_calibration[0].valid,
               "disabled external auto-calibration does not adopt candidates");
        consumer._param_sens_imu_autocal.set(true);
        consumer.Run();
        expect(consumer._accel_learned_calibration[0].valid && consumer._gyro_learned_calibration[0].valid &&
                   consumer._accel_calibration.offset().norm() == 0.f &&
                   consumer._gyro_calibration.offset().norm() == 0.f,
               "armed external consumer adopts candidates without saving calibration");
        consumer._armed = false;
        consumer._in_flight_calibration_check_timestamp_last = clock_us;
        consumer.Run();
        expect(consumer._accel_calibration.offset()(0) == .125f && consumer._gyro_calibration.offset()(0) == .03125f,
               "disarmed external consumer alone saves eligible offsets");

        // Known calibration: exercise both strict save thresholds in the actual consumer.
        for (int side : {-1, 0, 1})
        {
            float const accel = side < 0    ? std::nextafter(.05f, 0.f)
                                : side == 0 ? .05f
                                            : std::nextafter(.05f, INFINITY);
            float const gyro = side < 0 ? std::nextafter(.01f, 0.f) : side == 0 ? .01f : std::nextafter(.01f, INFINITY);
            consumer._accel_calibration._offset = {};
            consumer._gyro_calibration._offset = {};
            consumer._accel_calibration._calibration_index = consumer._gyro_calibration._calibration_index = 0;
            consumer._accel_calibration._calibration_count = consumer._gyro_calibration._calibration_count = 1;
            consumer._accel_learned_calibration[0] = {{accel, 0.f, 0.f}, {.0001f, .0001f, .0001f}, true};
            consumer._gyro_learned_calibration[0] = {{gyro, 0.f, 0.f}, {.0001f, .0001f, .0001f}, true};
            consumer._accel_cal_available = consumer._gyro_cal_available = true;
            consumer.SensorCalibrationSaveAccel();
            consumer.SensorCalibrationSaveGyro();
            expect(consumer._accel_calibration.offset()(0) == (side > 0 ? accel : 0.f) &&
                       consumer._gyro_calibration.offset()(0) == (side > 0 ? gyro : 0.f),
                   "actual calibrated consumer saves only strictly above its accel/gyro offset threshold");
        }
        float const next_accel_offset = .25f, next_gyro_offset = .125f;
        expect(param_set_no_notification(param_find("CAL_ACC0_XOFF"), &next_accel_offset) == 0 &&
                   param_set_no_notification(param_find("CAL_GYRO0_XOFF"), &next_gyro_offset) == 0,
               "calibration change is confined to the isolated fixture parameter store");
        consumer._accel_learned_calibration[0].valid = consumer._gyro_learned_calibration[0].valid = true;
        expect(consumer.ParametersUpdate(true) && !consumer._accel_learned_calibration[0].valid &&
                   !consumer._gyro_learned_calibration[0].valid,
               "actual calibration change clears retained consumer candidates");

        // Feed the actual new calibration counts back through production ingress once.
        qualify_bias_monitors(session);
        test.m_sample.accel_calibration_count = consumer._accel_calibration.calibration_count();
        test.m_sample.gyro_calibration_count = consumer._gyro_calibration.calibration_count();
        auto input = FormalEskf::decode_imu(test.m_sample);
        input.time_us += 4000;
        clock_us = input.time_us;
        module.process_imu(input);
        expect(!session.accelerometer_stability().stable && !session.gyroscope_stability().stable,
               "consumer calibration feedback clears affected monitors at admitted source boundary");
    }

    static void bias_calibration_roundtrip(bool transitions)
    {
        // Advertise the real producer first so it owns vehicle_imu instance zero.
        sensors::VehicleIMU consumer(0, 0, 0, ::px4::wq_configurations::INS0);
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        // Declared estimated-bias/PSD prior, not a physical convergence claim.
        // The real monitor must earn qualification on subsequent completed Run calls.
        session.m_state.b_a = FormalEskf::vector3(.12, 0., 0.);
        session.m_state.b_g = FormalEskf::vector3(.025, 0., 0.);
        for (unsigned row = 9; row < 15; ++row)
        {
            for (unsigned col = 0; col < 15; ++col)
            {
                session.m_covariance(row, col) = session.m_covariance(col, row) = row == col ? .0001 : 0.;
            }
        }
        auto const initial_source = session.imu_history().source();
        session.m_accelerometer_stability.reset(initial_source.accelerometer_id,
                                                initial_source.accelerometer_calibration);
        session.m_gyroscope_stability.reset(initial_source.gyroscope_id, initial_source.gyroscope_calibration);
        test.m_sample.delta_velocity[0] = .12f * .004f;
        test.m_sample.delta_angle[0] = .025f * .004f;
        estimator_sensor_bias_s wire{};
        bool qualified = false;
        for (unsigned tick = 0; tick < 7500 && !qualified; ++tick)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &wire);
            qualified =
                wire.accel_bias_valid && wire.accel_bias_stable && wire.gyro_bias_valid && wire.gyro_bias_stable;
        }
        expect(qualified && !session.fault() && wire.accel_bias[0] > .01f && wire.gyro_bias[0] > .01f,
               "real completed estimates earn ten-second qualification and publish eligible nonzero bias");
        if (!qualified)
        {
            return;
        }
        if (transitions)
        {
            test.m_sample.delta_velocity_clipping = 1;
            for (unsigned tick = 0; tick < 100; ++tick)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }
            expect(session.accelerometer_stability().stable && !session.accelerometer_stability().learning &&
                       session.state().b_a(0) > .01 && !session.fault(),
                   "actual clipping pauses qualification while retained stable bias remains in use");
            auto const eligible = session.accelerometer_stability().eligible_us;
            f.Run();
            expect(session.accelerometer_stability().eligible_us == eligible,
                   "a timer-only report cannot earn additional paused eligibility");
            test.m_landed = test.m_at_rest = false;
            for (unsigned tick = 0; tick < 100; ++tick)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }
            f.publish_status(clock_us);
            orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &wire);
            expect(!session.accelerometer_stability().stable && !session.gyroscope_stability().stable &&
                       !wire.accel_bias_stable && !wire.gyro_bias_stable && wire.accel_bias_valid &&
                       wire.gyro_bias_valid && session.state().b_a(0) > .01 && session.state().b_g(0) > .01 &&
                       !session.fault(),
                   "delayed actual takeoff clears qualification without invalidating or discarding the bias estimates");
            return;
        }
        consumer._accel_calibration.set_device_id(wire.accel_device_id);
        consumer._gyro_calibration.set_device_id(wire.gyro_device_id);
        (void)consumer.ParametersUpdate(true);
        consumer._param_sens_imu_autocal.set(false);
        consumer._armed = true;
        consumer._in_flight_calibration_check_timestamp_last = 0;
        consumer.Run();
        expect(!consumer._accel_learned_calibration[0].valid && !consumer._gyro_learned_calibration[0].valid,
               "external auto-calibration OFF ignores the actual eligible module message");
        consumer._param_sens_imu_autocal.set(true);
        consumer.Run();
        expect(consumer._accel_learned_calibration[0].valid && consumer._gyro_learned_calibration[0].valid &&
                   consumer._accel_calibration.offset().norm() == 0.f &&
                   consumer._gyro_calibration.offset().norm() == 0.f,
               "armed actual consumer retains the real candidate without committing offsets");
        auto const accel = consumer._accel_learned_calibration[0].offset;
        auto const gyro = consumer._gyro_learned_calibration[0].offset;
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            expect(accel(axis) == wire.accel_bias[axis] && gyro(axis) == wire.gyro_bias[axis],
                   "zero-installation calibration adopts the published nonzero bias and no other estimate");
        }
        consumer._armed = false;
        consumer._in_flight_calibration_check_timestamp_last = clock_us;
        consumer.Run();
        expect(consumer._accel_calibration.offset() == accel && consumer._gyro_calibration.offset() == gyro,
               "disarmed VehicleIMU commits the candidates through real calibration owners");
        float saved_accel{}, saved_gyro{};
        param_get(param_find("CAL_ACC0_XOFF"), &saved_accel);
        param_get(param_find("CAL_GYRO0_XOFF"), &saved_gyro);
        expect(saved_accel == accel(0) && saved_gyro == gyro(0), "only external consumer persists calibration values");
        auto const original = session.imu_history().source();
        auto const admissions = session.diagnostics(clock_us).imu_admissions;
        // Only VehicleIMU publishes this interval; keep both uORB handles alive
        // because unadvertise invalidates the shared node, not just one handle.
        expect(consumer._vehicle_imu_pub.get_instance() == 0, "actual producer owns the selected IMU instance");
        matrix::Vector3f const raw_accel{.12f, 0.f, -9.80665f}, raw_gyro{.025f, 0.f, 0.f};
        // One raw interval per 4 ms output in this producer-boundary fixture.
        consumer._accel_integrator.set_reset_samples(1);
        consumer._gyro_integrator.set_reset_samples(1);
        consumer._accel_integrator.put(raw_accel, 0.f);
        consumer._gyro_integrator.put(raw_gyro, 0.f);
        consumer._accel_integrator.put(raw_accel, .004f);
        consumer._gyro_integrator.put(raw_gyro, .004f);
        test.m_sample.timestamp_sample += 4000;
        clock_us = test.m_sample.timestamp_sample;
        consumer._gyro_timestamp_sample_last = clock_us;
        consumer._gyro_timestamp_last = clock_us;
        expect(consumer.Publish(), "actual calibrated producer integrates and publishes the next IMU interval");
        uORB::Subscription delivered{ORB_ID(vehicle_imu)};
        unsigned delivered_count = 0;
        while (delivered.update(&test.m_sample))
        {
            ++delivered_count;
        }
        expect(delivered_count > 0 && test.m_sample.accel_calibration_count != original.accelerometer_calibration &&
                   test.m_sample.gyro_calibration_count != original.gyroscope_calibration &&
                   std::abs(test.m_sample.delta_velocity[0] - (.12f - accel(0)) * .004f) < 1e-8f &&
                   std::abs(test.m_sample.delta_angle[0] - (.025f - gyro(0)) * .004f) < 1e-9f,
               "real producer applies saved offsets and supplies new versions on instance zero");
        f.Run();
        expect(!session.fault() &&
                   session.imu_history().source().accelerometer_calibration == test.m_sample.accel_calibration_count &&
                   session.imu_history().source().gyroscope_calibration == test.m_sample.gyro_calibration_count &&
                   !session.accelerometer_stability().stable && !session.gyroscope_stability().stable &&
                   session.diagnostics(clock_us).imu_admissions == admissions + 1 &&
                   session.imu_source_changes().accelerometer_time_us == clock_us &&
                   session.imu_source_changes().gyroscope_time_us == clock_us,
               "actual uORB input applies the calibration change once and clears both qualifications");
        auto const source = session.imu_history().source();
        auto const changed_at = clock_us;
        for (unsigned tick = 0; tick < 70; ++tick)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        expect(session.imu_history().source().matches(source) && !session.fault() &&
                   session.accelerometer_stability().eligible_us < 1000000 &&
                   session.gyroscope_stability().eligible_us < 1000000 &&
                   session.imu_source_changes().accelerometer_time_us == changed_at &&
                   session.imu_source_changes().gyroscope_time_us == changed_at,
               "draining old delayed history cannot restore old-sensor qualification");
    }

    static void diagnostic_events()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        using Group = FormalEskf::session_type::Group;
        using Ratio = formal_eskf::px4::InnovationRatio;
        std::array<unsigned, 6> evaluations{}, fusion_events{};
        bool positive = false, negative = false;
        test.m_latitude_deg += .00002;
        test.m_longitude_deg -= .00003;
        test.m_gps_altitude += .2;
        test.m_baro_altitude += .3f;
        test.m_magnetic_east = .02f;
        for (unsigned tick = 0; tick < 300; ++tick)
        {
            auto const previous = session.m_reports;
            auto const position = f.m_position_ratios;
            auto const velocity = f.m_velocity_ratios;
            auto const magnetic = f.m_magnetic_ratios;
            auto const height = f.m_height_ratios;
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            FormalEskf::Diagnostics view{};
            expect(f.read_diagnostics(view) && view.time_us == clock_us &&
                       view.sample_time_us == session.fusion_time_us(),
                   "snapshot capture and delayed estimate epochs remain distinct");
            for (Group group :
                 {Group::gnss_position, Group::gnss_velocity, Group::gnss_height, Group::barometer, Group::magnetic})
            {
                auto const index = static_cast<std::size_t>(group);
                auto const & report = session.report(group);
                if (report.counts.evaluations == previous[index].counts.evaluations || !report.gate_valid)
                {
                    continue;
                }
                ++evaluations[index];
                auto const & captured = view.session.groups[index];
                expect(captured.epoch.order == report.epoch.order &&
                           captured.epoch.raw_time_us == report.epoch.raw_time_us &&
                           captured.epoch.selection_time_us == report.epoch.selection_time_us &&
                           captured.epoch.arrival_time_us == report.epoch.arrival_time_us &&
                           captured.epoch.evaluation_time_us == session.fusion_time_us() &&
                           captured.epoch.device_id == report.epoch.device_id && captured.outcome == report.outcome &&
                           captured.innovation == report.innovation && captured.variance == report.variance &&
                           captured.test_ratio == report.test_ratio &&
                           captured.fusion_innovation == report.fusion_innovation &&
                           report.epoch.selection_time_us < report.epoch.raw_time_us &&
                           report.epoch.raw_time_us == report.epoch.arrival_time_us &&
                           report.epoch.evaluation_time_us < view.time_us,
                       "actual group residuals retain raw/selection/arrival/evaluation provenance in the exchanged "
                       "snapshot");
                for (unsigned axis = 0; axis < report.dimension; ++axis)
                {
                    Ratio const & before = group == Group::gnss_position   ? position[axis]
                                           : group == Group::gnss_velocity ? velocity[axis]
                                           : group == Group::magnetic      ? magnetic[axis]
                                                                           : height[group == Group::barometer ? 0 : 1];
                    Ratio const & after = group == Group::gnss_position   ? f.m_position_ratios[axis]
                                          : group == Group::gnss_velocity ? f.m_velocity_ratios[axis]
                                          : group == Group::magnetic
                                              ? f.m_magnetic_ratios[axis]
                                              : f.m_height_ratios[group == Group::barometer ? 0 : 1];
                    if (report.outcome == formal_eskf::runtime::FusionDiagnostic::Outcome::checked)
                    {
                        expect(after.time_us == before.time_us && after.filtered == before.filtered &&
                                   report.last_correction_us == previous[index].last_correction_us,
                               "health-only gate evaluation is fresh evidence but cannot claim a fusion or update its "
                               "reporting filter");
                        continue;
                    }
                    ++fusion_events[index];
                    expect(before.time_us != 0 && std::isfinite(before.filtered) &&
                               report.epoch.selection_time_us > before.time_us,
                           "reporting sequence has an actual finite preceding measurement, not a seed fallback");
                    double const dt = double(report.epoch.selection_time_us - before.time_us) * 1e-6;
                    expect(dt >= .001 && dt <= 1., "fixture isolates the interior reporting-filter interval");
                    double const input = report.innovation[axis] > 0   ? -report.test_ratio[axis]
                                         : report.innovation[axis] < 0 ? report.test_ratio[axis]
                                                                       : 0.;
                    double const expected = (.5 * before.filtered + dt * input) / (.5 + dt);
                    expect(after.time_us == report.epoch.selection_time_us &&
                               std::abs(after.filtered - expected) < 1e-12,
                           "real selected-event wiring reverses residual sign exactly once and updates the reporting "
                           "filter once");
                    positive |= report.innovation[axis] > 1e-4;
                    negative |= report.innovation[axis] < -1e-4;
                }
            }
            auto const ratios = object_bytes(f.m_height_ratios);
            auto const order = session.m_evaluation_order;
            for (unsigned repeat = 0; repeat < 3; ++repeat)
            {
                f.publish_status(clock_us);
                expect(f.read_diagnostics(view), "repeat read/publication without new measurement");
            }
            expect(ratios == object_bytes(f.m_height_ratios) && session.m_evaluation_order == order,
                   "extra reporting does not re-evaluate or re-filter a consumed observation");
        }
        expect(!session.fault() && positive && negative && evaluations[0] > 0 && evaluations[1] > 0 &&
                   evaluations[2] > 0 && evaluations[3] > 0 && evaluations[5] > 0 && fusion_events[0] > 0 &&
                   fusion_events[1] > 0 && fusion_events[2] > 0 && fusion_events[3] > 0 && fusion_events[5] > 0,
               "all five gated source groups are actually exercised with both residual signs");
    }

    static void diagnostic_reset_events()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        using Group = FormalEskf::session_type::Group;
        std::array<Group, 4> const groups{Group::gnss_position, Group::gnss_velocity, Group::gnss_height,
                                          Group::magnetic};
        std::array<std::uint64_t, 4> resets{};
        std::array<bool, 4> reset{};
        bool magnetic_cleared = false;
        for (unsigned group = 0; group < groups.size(); ++group)
        {
            resets[group] = session.report(groups[group]).counts.resets;
        }
        ++test.m_gps_device;
        ++test.m_baro_device;
        ++test.m_mag_calibration;
        for (unsigned tick = 0; tick < 6000; ++tick)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            for (unsigned group = 0; group < groups.size(); ++group)
            {
                auto const & report = session.report(groups[group]);
                auto const & ratio = group == 0   ? f.m_position_ratios[0]
                                     : group == 1 ? f.m_velocity_ratios[0]
                                     : group == 2 ? f.m_height_ratios[1]
                                                  : f.m_magnetic_ratios[0];
                magnetic_cleared |= group == 3 && ratio.time_us == 0 && std::isnan(ratio.filtered);
                if (report.counts.resets > resets[group])
                {
                    expect(report.reset.committed && ratio.filtered == 0. &&
                               ratio.time_us == report.reset.epoch.selection_time_us,
                           "actual source recovery reset overrides any same-cycle measurement filter result");
                    reset[group] = true;
                    resets[group] = report.counts.resets;
                }
            }
        }
        expect(!session.fault() && magnetic_cleared &&
                   std::all_of(reset.begin(), reset.end(), [](bool seen) { return seen; }),
               "real source/calibration changes clear old reporting history and reach all four independent recovery "
               "resets");
        // Adapter ordering partitions with explicit event fixtures. The real
        // source/reset producer path is checked above; these isolate simultaneous flags.
        auto const covariance = session.covariance();
        for (unsigned stage = 0; stage < 3; ++stage)
        {
            for (auto & ratio : f.m_position_ratios)
            {
                ratio = {clock_us - 1000, 7.};
            }
            for (auto & event : session.m_innovations.position)
            {
                event = {true, stage >= 1, stage == 2, clock_us, 3., 2.};
            }
            f.update_innovations();
            for (auto const & ratio : f.m_position_ratios)
            {
                expect(stage == 0 ? ratio.time_us == 0 && std::isnan(ratio.filtered)
                                  : ratio.time_us == clock_us && ratio.filtered == (stage == 1 ? 2. : 0.),
                       "clear precedes unsigned first-measurement seed; reset follows that measurement");
            }
            expect(same_bits(covariance, session.covariance()),
                   "report event processing does not touch estimator covariance");
        }
    }

    static void innovation_reporting()
    {
        InsSessionTest test;
        using formal_eskf::px4::InnovationRatio;
        InnovationRatio ratio;
        expect(std::isnan(ratio.filtered), "unobserved ratio is unavailable");

        ratio.update(1000000U, -1., 1.);
        expect(ratio.filtered == 1., "first sample seeds unsigned ratio as in PX4");

        ratio.update(1500000U, -1., 1.);
        expect(ratio.filtered == 0., "signed opposite innovation cancels at alpha=0.5");

        ratio.update(1500000U, -1., 1.);
        expect(ratio.filtered == 1., "repeated sample epoch reseeds rather than subtracting unsigned time");

        ratio.update(1400000U, -1., 2.);
        expect(ratio.filtered == 2., "regressed diagnostic epoch reseeds");

        ratio.reset(2000000U);
        ratio.update(2000001U, 1., 1.);
        expect(std::abs(ratio.filtered - 1. / 501.) < 1e-14, "minimum interval is one millisecond");

        ratio.reset(3000000U);
        ratio.update(13000000U, -1., 1.);
        expect(std::abs(ratio.filtered + 2. / 3.) < 1e-14, "maximum interval is one second");

        ratio.update(14000000U, 1., 100.);
        expect(ratio.filtered == 4., "large positive filtered outlier is limited");

        ratio.update(15000000U, -1., 100.);
        expect(ratio.filtered == -4., "large negative filtered outlier is limited");

        ratio.update(16000000U, 1., NAN);
        expect(std::isnan(ratio.filtered), "missing diagnostics cannot become a perfect residual");

        ratio.update(17000000U, 1., 100.);
        expect(ratio.filtered == 4., "recovered diagnostics are also limited");

        ratio.reset(18000000U);
        expect(ratio.filtered == 0. && ratio.time_us == 18000000U, "successful state reset clears reporting history");
    }

    static void heading_readiness(bool calibration_change)
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto const resets = f.m_session.m_resets.attitude_count;
        if (calibration_change)
        {
            ++test.m_mag_calibration;
        }
        else
        {
            ++test.m_mag_device;
        }

        bool unavailable = false, alignment_lost = false, unsafe = false;
        bool horizontal_retained = true;
        estimator_status_s status{};
        for (unsigned i = 0; i < 500U; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
            auto const validity = f.m_session.output_validity(clock_us);
            f.publish_status(clock_us);
            orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
            if (!validity.magnetic)
            {
                unavailable = true;
                alignment_lost |= !f.m_session.m_heading_aligned;
                horizontal_retained &= validity.gps;
                unsafe |= status.pre_flt_fail_innov_heading;
            }
        }

        expect(unavailable && alignment_lost && horizontal_retained && !f.m_session.m_fault,
               "real ground magnetic source/calibration replacement loses heading while GNSS remains valid");
        expect(!unsafe, "missing heading does not veto independent tilt-only service during source replacement");
        expect(f.m_session.m_resets.attitude_count > resets && f.m_session.output_validity(clock_us).magnetic &&
                   !status.pre_flt_fail_innov_heading,
               "successful magnetic realignment restores preflight readiness without changing GNSS fusion");
    }

    static void diagnostic_mask_transitions()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        f.m_session.m_gnss.position_rejected = false;
        f.m_session.m_gnss.velocity_rejected = false;
        f.update_status_changes(clock_us);
        auto before = f.m_status_changes.innovation_count;
        auto const publication = f.m_last_status;
        // Both bits change in one completed boundary: one whole-mask transition.
        f.m_session.m_gnss.position_rejected = f.m_session.m_gnss.velocity_rejected = true;
        f.update_status_changes(clock_us + 1);
        f.m_session.m_gnss.position_rejected = f.m_session.m_gnss.velocity_rejected = false;
        f.update_status_changes(clock_us + 2);
        expect(f.m_status_changes.innovation_count == before + 2 && f.m_last_status == publication,
               "A-B-A between publications counts two completed transitions, not individual bits");

        before = f.m_status_changes.innovation_count;
        f.publish_status(clock_us + 3);
        f.publish_status(clock_us + 4);
        expect(f.m_status_changes.innovation_count == before, "publishing retained masks does not count transitions");

        f.m_status_changes.innovation_count = UINT32_MAX;
        f.m_session.m_gnss.position_rejected = true;
        f.update_status_changes(clock_us + 5);
        expect(f.m_status_changes.innovation_count == 0, "external mask count retains uint32 modulo wrap");

        auto const control = f.m_status_changes.control_count;
        f.update_status_changes(clock_us + 10000000);
        expect(f.m_status_changes.control_count == control + 1, "no-IMU expiry reaches completed mask comparison");

        f.update_diagnostics(clock_us);
        FormalEskf::Diagnostics view;
        expect(f.read_diagnostics(view) && view.session.gnss_quality_evaluated &&
                   view.session.gnss_quality_epoch.selection_time_us <= view.session.covariance_time_us &&
                   view.session.output_time_us > view.session.covariance_time_us,
               "adapter snapshot retains actual quality and separate current/delayed epochs");
    }

    static void diagnostic_flags()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        f.m_session.m_gnss.position_test_ratio = 0.25;
        f.m_session.m_gnss.velocity_test_ratios = FormalEskf::vector3(0.25, 0.25, 0.25);
        for (auto & ratio : f.m_position_ratios)
        {
            ratio = {};
            ratio.update(f.m_session.m_time_us, -1., 0.25);
        }

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            f.m_velocity_ratios[axis] = {};
            f.m_velocity_ratios[axis].update(f.m_session.m_time_us, -1., 0.25);
            f.m_magnetic_ratios[axis] = {};
            f.m_magnetic_ratios[axis].update(f.m_session.m_time_us, -1., 0.25);
        }

        f.update_status_changes(clock_us);
        f.publish_status(clock_us);
        estimator_status_s status{};
        estimator_status_flags_s flags{};
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        expect(!status.pre_flt_fail_innov_pos_horiz && !status.pre_flt_fail_innov_vel_horiz &&
                   !status.pre_flt_fail_innov_heading,
               "preflight threshold equality is accepted");
        expect(status.pos_test_ratio == 0.5f && status.vel_test_ratio == 0.5f && std::isnan(status.tas_test_ratio) &&
                   std::isnan(status.hagl_test_ratio),
               "summary ratio is amplitude-scaled; absent estimators do not report perfect zero residual");

        auto const initial = flags;
        auto const ratio_before = f.m_magnetic_ratios[0];
        f.update_status_changes(clock_us);
        f.publish_status(clock_us);
        expect(f.m_magnetic_ratios[0].filtered == ratio_before.filtered &&
                   f.m_magnetic_ratios[0].time_us == ratio_before.time_us,
               "publication does not advance innovation filtering");

        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        expect(flags.control_status_changes == initial.control_status_changes &&
                   flags.fault_status_changes == initial.fault_status_changes &&
                   flags.innovation_fault_status_changes == initial.innovation_fault_status_changes,
               "repeated status publication is not a state change");

        f.m_session.m_gnss.position_test_ratio = 0.75;
        f.m_session.m_gnss.velocity_test_ratios = FormalEskf::vector3(0.75, 0.75, 0.01);
        for (auto & ratio : f.m_position_ratios)
        {
            ratio.update(f.m_session.m_time_us, -1., 0.75);
        }

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            f.m_velocity_ratios[axis].update(f.m_session.m_time_us, -1., axis == 2 ? 0.01 : 0.75);
            f.m_magnetic_ratios[axis].update(f.m_session.m_time_us, -1., 0.75);
        }

        f.update_status_changes(clock_us);
        f.publish_status(clock_us);
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        expect(status.pre_flt_fail_innov_pos_horiz && status.pre_flt_fail_innov_vel_horiz &&
                   status.pre_flt_fail_innov_heading && !status.pre_flt_fail_innov_vel_vert && !flags.reject_hor_pos &&
                   !flags.reject_hor_vel,
               "preflight warning at 0.5 is distinct from measurement rejection at 1");

        f.m_session.m_gnss.position_test_ratio = 2.;
        f.m_session.m_gnss.position_rejected = true;
        f.m_session.m_magnetic.observation.field.diagnostics_valid = true;
        f.m_session.m_magnetic.observation.field.failures.strength = true;
        f.m_session.m_gravity.active = true;
        f.update_status_changes(clock_us);
        f.publish_status(clock_us);
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        expect(flags.reject_hor_pos && (status.solution_status_flags & (1U << 10)) != 0 &&
                   flags.innovation_fault_status_changes == initial.innovation_fault_status_changes + 1,
               "GNSS rejection is diagnosed without being classified as numerical failure");
        expect(status.pre_flt_fail_mag_field_disturbed && (status.control_mode_flags & (1ULL << 16)) != 0 &&
                   (status.control_mode_flags & (1ULL << 34)) != 0 && flags.cs_gravity_vector &&
                   flags.control_status_changes == initial.control_status_changes + 1,
               "packed and named control flags share disturbance and gravity state");

        FormalEskf::vertical_health_type::Sample sample;
        f.m_session.m_vertical_health.reset();
        sample.time_us = f.m_session.m_time_us - 500000U;
        sample.average_interval_s = 0.004;
        sample.clipping_available = true;
        sample.clipped = {true, true, true};
        FormalEskf::vertical_health_type::Observations observations;
        observations.gnss_velocity_down = {true, 10., 1.};
        observations.barometer_height = {true, 10., 1.};
        for (unsigned i = 0; i < 125U; ++i)
        {
            sample.time_us += 4000U;
            expect(formal_eskf::succeeded(f.m_session.m_vertical_health.update(sample, observations)),
                   "vertical fault setup");
        }

        f.update_status_changes(clock_us);
        f.publish_status(clock_us);
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        expect(flags.fs_bad_acc_vertical && flags.fs_bad_acc_clipping &&
                   status.filter_fault_flags == ((1U << 10) | (1U << 11)) &&
                   (status.solution_status_flags & (1U << 11)) != 0 &&
                   flags.fault_status_changes == initial.fault_status_changes + 1,
               "actual vertical/clipping faults use PX4's current bits, not obsolete bit 16");

        f.m_session.m_vertical_health.reset();
        f.update_status_changes(clock_us);
        f.publish_status(clock_us);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        expect(!flags.fs_bad_acc_vertical && !flags.fs_bad_acc_clipping &&
                   flags.fault_status_changes == initial.fault_status_changes + 2,
               "fault recovery is also a status transition");
    }

    static void navigation_output_contract()
    {
        // TC-R-NAV-OUTPUT-01/03/04: actual topics retain the reference/phase contract.
        InsSessionTest test;
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        for (unsigned i = 0; i < 2000; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        auto & f = test.m_filter;
        auto & session = f.m_session;
        vehicle_local_position_s local{};
        vehicle_global_position_s global{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
        expect(local.timestamp_sample != 0 && local.ref_timestamp == 0 && std::isnan(local.ref_lat) &&
                   std::isnan(local.ref_lon) && std::isnan(local.ref_alt) && !local.xy_global && !local.z_global &&
                   global.timestamp == 0,
               "unattached local service has no invented reference or fresh global publication");

        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = true;
        for (unsigned i = 0; i < 8500; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        expect(session.navigation_frame().initialized() && session.heading_aligned(), "actual geographic attachment");
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
        auto const last_global = global.timestamp;
        session.m_heading_aligned = false;
        f.m_last_output = session.output_predictor().current().time_us - 10000;
        clock_us += 1;
        f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
        expect(global.timestamp == last_global, "stored origin without admitted heading cannot refresh global topic");
        session.m_heading_aligned = true;

        // TC-R-NAV-OUTPUT-02: unmodified pinned position controller consumes actual reset topics.
        MulticopterPositionControl control;
        vehicle_local_position_s old{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &old);
        trajectory_setpoint_s setpoint{};
        control.adjustSetpointForEKFResets(old, setpoint); // Synchronize the consumer's prior counters.
        setpoint.timestamp = old.timestamp;
        setpoint.position[0] = 10.f;
        setpoint.position[1] = 20.f;
        setpoint.position[2] = -5.f;
        setpoint.yaw = .2f;
        expect(session.reset_output({}, {}, FormalEskf::vector3(1., -2., .5),
                                    {.horizontal_position = true, .height_count = 1}),
               "real body point reset");
        f.m_last_output = session.output_predictor().current().time_us - 10000;
        clock_us += 1;
        f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        control.adjustSetpointForEKFResets(local, setpoint);
        expect(std::abs(setpoint.position[0] - (10.f + local.delta_xy[0])) < 1e-6f &&
                   std::abs(setpoint.position[1] - (20.f + local.delta_xy[1])) < 1e-6f &&
                   std::abs(setpoint.position[2] - (-5.f + local.delta_z)) < 1e-6f,
               "actual pinned controller shifts an older setpoint by the published body deltas");
        auto const once = setpoint;
        control.adjustSetpointForEKFResets(local, setpoint);
        expect(std::memcmp(&once, &setpoint, sizeof(once)) == 0, "same reset publication cannot shift setpoint twice");

        expect(session.reset_output({}, {}, FormalEskf::vector3(2., 0., 0.), {.horizontal_position = true}),
               "second reset transaction");
        f.m_last_output = session.output_predictor().current().time_us - 10000;
        clock_us += 1;
        f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        setpoint.timestamp = local.timestamp;
        auto const newer = setpoint;
        control.adjustSetpointForEKFResets(local, setpoint);
        expect(std::memcmp(&newer, &setpoint, sizeof(newer)) == 0,
               "a setpoint from the new reference epoch is not shifted again");

        FormalEskf::quaternion_type tilted_reset;
        expect(formal_eskf::succeeded(
                   FormalEskf::quaternion_type::from_coefficients(.8, .3, .4, std::sqrt(.11), 1e-6, tilted_reset)) &&
                   session.reset_output(tilted_reset, {}, {}, {.attitude = true}),
               "non-pure-yaw reset setup");
        f.m_last_output = session.output_predictor().current().time_us - 10000;
        clock_us += 1;
        f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        auto const & q = session.resets().attitude_delta.coefficients();
        double const yaw = std::atan2(2. * (q(0) * q(3) + q(1) * q(2)), 1. - 2. * (q(2) * q(2) + q(3) * q(3)));
        expect(std::abs(double(local.delta_heading) - yaw) < 2e-7,
               "heading reset is Euler yaw of the full rotation, not the pure-yaw shortcut");
    }

    static void navigation_covariance_frame()
    {
        for (double roll : {0., 0.7, std::numbers::pi / 2.})
        {
            InsSessionTest test;
            test.warmup();
            auto & f = test.m_filter;
            matrix::Euler<double> const angles(roll, 0., 0.4);
            matrix::Dcm<double> const R(angles);
            matrix::Quaternion<double> const q(angles);
            expect(formal_eskf::succeeded(FormalEskf::quaternion_type::from_coefficients(q(0), q(1), q(2), q(3), 1e-6,
                                                                                         f.m_session.m_state.q_nb)),
                   "delayed covariance attitude");

            matrix::SquareMatrix<double, 3> P;
            P.setZero();
            P(0, 0) = 0.02;
            P(1, 1) = 0.25;
            P(2, 2) = 0.001;
            P(0, 1) = P(1, 0) = 0.001;
            P(1, 2) = P(2, 1) = 0.003;
            for (std::size_t row = 0; row < 3; ++row)
            {
                for (std::size_t column = 0; column < 3; ++column)
                {
                    f.m_session.m_covariance(6 + row, 6 + column) = P(row, column);
                }
            }

            auto const before = f.m_session.m_covariance;
            formal_eskf::geodesy::GeodeticPosition point;
            expect(formal_eskf::succeeded(f.m_session.m_navigation_frame.geographic(f.m_session.m_state.p_n, point)),
                   "delayed point");

            auto const A =
                oracle_ned(point.latitude_deg, point.longitude_deg) * oracle_ned(47.397742, 8.545594).transpose();
            auto const expected = A * R * P * R.transpose() * A.transpose();
            auto const variance = f.m_session.rotation_variance_n();
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                expect(std::abs(variance(axis) - expected(axis, axis)) < 1e-12,
                       "NED variance rotates the complete body covariance, including correlations");
            }

            expect(f.m_session.magnetic_heading_aiding(), "heading fixture has active aiding");
            expect(f.m_session.magnetic_heading_valid() == (expected(2, 2) < 0.1),
                   "heading validity uses navigation Down variance, not body Z variance");

            f.m_last_output = f.m_session.m_output.current().time_us - 10000U;
            f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
            vehicle_local_position_s local{};
            vehicle_odometry_s odometry{};
            orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
            orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
            expect(std::abs(double(local.heading_var) - expected(2, 2)) < 2e-8 &&
                       std::abs(double(local.tilt_var) - expected(0, 0) - expected(1, 1)) < 2e-8 &&
                       local.heading_good_for_control == (expected(2, 2) < 0.1),
                   "local heading/tilt and validity share the delayed navigation covariance");
            expect(odometry.orientation_variance[0] == float(P(0, 0)) &&
                       odometry.orientation_variance[1] == float(P(1, 1)) &&
                       odometry.orientation_variance[2] == float(P(2, 2)) &&
                       same_bits(before, f.m_session.m_covariance),
                   "odometry retains body rotation variances without mutating the core covariance");
        }
    }

    static void dateline_output()
    {
        for (double direction : {-1., 1.})
        {
            InsSessionTest test;
            test.warmup();
            auto & f = test.m_filter;
            f.m_session.m_origin.projection.set_origin(0., direction * 179.999, f.m_session.m_origin.time_us);
            f.m_session.m_navigation_frame = {};
            expect(formal_eskf::succeeded(f.m_session.m_navigation_frame.initialize({0., direction * 179.999, 535.})),
                   "dateline working frame");

            f.m_session.m_state.p_n = FormalEskf::vector3(0., direction * 1500., 0.);
            expect(f.m_session.m_output.apply_reset({}, {}, f.m_session.m_state.p_n), "dateline output setup");

            auto const state_before = f.m_session.m_state;
            auto const position_counter = f.m_session.m_resets.position_count;
            double latitude{}, longitude{};
            MapProjection{f.m_session.m_origin.projection.latitude_deg(),
                          f.m_session.m_origin.projection.longitude_deg()}
                .reproject(f.m_session.m_state.p_n(0), f.m_session.m_state.p_n(1), latitude, longitude);
            expect(std::abs(longitude) > 180., "raw projection crosses the longitude convention boundary");

            // At the equator this east displacement has an independent atan2 solution.
            auto const point_ecef =
                oracle_ecef(0., direction * 179.999, 535.) +
                oracle_ned(0., direction * 179.999).transpose() * matrix::Vector3<double>(0., direction * 1500., 0.);
            double const expected_longitude = std::atan2(point_ecef(1), point_ecef(0)) * 180. / std::numbers::pi;
            formal_eskf::geodesy::GeodeticPosition datum_point;
            expect(f.m_session.m_navigation_frame.geographic(f.m_session.m_state.p_n, datum_point) ==
                           formal_eskf::Status::success &&
                       f.m_session.update_height_datum(f.m_session.m_output.current().time_us, datum_point,
                                                       datum_point.height_ellipsoid_m - 47.),
                   "dateline navigation uses a nearby admitted height pair");

            auto const lookups = f.m_session.m_magnetic_model.lookup_count();
            auto const unavailable = f.m_session.m_statistics.mag_model_unavailable;
            f.m_session.m_mag_model_origin_time = 0; // Request a lookup at the current estimated position.
            f.m_session.m_origin.time_us = clock_us;
            expect(f.m_session.gps_position_valid(formal_eskf::px4::profile::gnss::maximum_aiding_age_us),
                   "dateline fixture has qualified horizontal aiding");

            update_magnetic_model(f);
            expect(f.m_session.m_magnetic_model.lookup_count() == lookups + 1U &&
                       f.m_session.m_statistics.mag_model_unavailable == unavailable && !f.m_session.m_fault,
                   "crossing the dateline preserves a valid WMM lookup");

            f.m_last_output = f.m_session.m_output.current().time_us - 10000U;
            f.publish(FormalEskf::decode_imu(test.m_sample).mean_rates());
            vehicle_global_position_s global{};
            vehicle_local_position_s local{};
            orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
            orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
            expect(global.lat_lon_valid && global.lon >= -180. && global.lon < 180. &&
                       std::abs(global.lon - expected_longitude) < 1e-7 && local.ref_lon == direction * 179.999 &&
                       double(local.y) * direction > 1400. && f.m_session.m_resets.position_count == position_counter &&
                       same_bits(state_before.p_n, f.m_session.m_state.p_n),
                   "global longitude wraps without changing local origin, state or reset history");
        }
    }

    static FormalEskf::status_type request_origin(FormalEskf & filter)
    {
        auto const & output = filter.m_session.m_output.current();
        auto const main = filter.m_session.frame_admission(filter.m_session.m_state.p_n, filter.m_session.m_state.v_n,
                                                           output.time_us);
        auto const current = filter.m_session.frame_admission(output.p_n, output.v_n, output.time_us);
        return filter.m_session.rebase_navigation(main, current);
    }

    static void profile_output()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        auto last_navigation = f.m_last_output;
        unsigned navigations = 0, status_updates = 0;
        for (unsigned i = 0; i < profile_ticks(1200); ++i)
        {
            auto const last_status = f.m_last_status;
            auto const prior_attitude = session.output_predictor().current().time_us;
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            vehicle_attitude_s attitude{};
            vehicle_local_position_s local{};
            vehicle_global_position_s global{};
            vehicle_odometry_s odometry{};
            estimator_status_s status{};
            estimator_sensor_bias_s bias{};
            orb_copy(ORB_ID(vehicle_attitude), test.m_outputs[0], &attitude);
            orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
            orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
            orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
            orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
            orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &bias);
            expect(!session.fault() && attitude.timestamp_sample == test.m_sample.timestamp_sample &&
                       attitude.timestamp_sample > prior_attitude && attitude.timestamp == clock_us,
                   "every admitted raw interval publishes real current attitude");
            if (local.timestamp_sample != last_navigation)
            {
                ++navigations;
                expect(local.timestamp_sample == test.m_sample.timestamp_sample &&
                           local.timestamp_sample - last_navigation >= 10000 &&
                           local.timestamp_sample - last_navigation <= 16000 &&
                           global.timestamp_sample == local.timestamp_sample &&
                           odometry.timestamp_sample == local.timestamp_sample && local.xy_valid &&
                           global.lat_lon_valid &&
                           session.output_predictor().fusion_time_us() == session.fusion_time_us(),
                       "navigation follows completed fusion and its rate limit with one coherent current epoch");
                last_navigation = local.timestamp_sample;
            }
            if (f.m_last_status != last_status)
            {
                ++status_updates;
                expect(status.timestamp_sample == session.fusion_time_us() &&
                           bias.timestamp_sample == session.fusion_time_us() && status.timestamp == clock_us &&
                           clock_us - last_status >= 100000,
                       "diagnostics retain the delayed epoch at the independently limited wall cadence");
            }
        }
        expect(navigations > 50 && status_updates > 8, "both cadence branches actually execute");
        auto const output_epoch = session.output_predictor().current().time_us;
        clock_us += 100001;
        f.Run();
        vehicle_attitude_s stale{};
        orb_copy(ORB_ID(vehicle_attitude), test.m_outputs[0], &stale);
        expect(!session.output_validity(clock_us).healthy && stale.timestamp_sample == output_epoch &&
                   session.output_predictor().current().time_us == output_epoch,
               "timer expiry cannot fabricate a new current estimate or restore valid output");
    }

    static void profile_partial_group(bool rebase)
    {
#if ESKF_CFG_IMU_ACCUMULATION
        InsSessionTest test;
        test.warmup();
        test.m_send_gps = test.m_send_magnetic = test.m_send_barometer = false;
        auto & f = test.m_filter;
        auto & session = f.m_session;
        auto & accumulator = session.m_imu_history.m_accumulator;
        // Enter a real unfinished body-frame group, after fully completed feedback.
        for (unsigned i = 0; i < 4 && accumulator.samples() == 0; ++i)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
        }
        expect(accumulator.samples() > 0 && !session.fault(), "reach an actual partial aggregate");
        auto const before = accumulator;
        auto const history_epoch = session.imu_history().fusion_time_us();
        auto const reset_count = session.resets().position_count;
        auto const generation = session.navigation_frame().generation();
        auto const translation = FormalEskf::vector3(600., 400., -12.);
        session.m_state.p_n = session.m_state.p_n + translation;
        expect(session.reset_output({}, {}, translation), "apply the real session reset transaction");
        if (rebase)
        {
            expect(request_origin(f) == formal_eskf::Status::success, "rebase with a retained unfinished group");
        }
        auto const & group = accumulator.m_group;
        expect(accumulator.samples() == before.samples() && accumulator.endpoint() == before.endpoint() &&
                   accumulator.mean_interval_s() == before.mean_interval_s() &&
                   same_bits(accumulator.m_rotation.coefficients(), before.m_rotation.coefficients()) &&
                   same_bits(group.sample.delta_velocity_b, before.m_group.sample.delta_velocity_b) &&
                   group.start_time_us == before.m_group.start_time_us &&
                   group.sample.angular_period_us == before.m_group.sample.angular_period_us &&
                   group.sample.acceleration_period_us == before.m_group.sample.acceleration_period_us &&
                   session.imu_history().fusion_time_us() == history_epoch &&
                   session.navigation_frame().generation() == generation + unsigned(rebase) &&
                   session.resets().position_count == std::uint8_t(reset_count + 1),
               "navigation-frame events preserve raw body-frame motion, unfinished schedule and IMU ownership");
        auto const predictions = session.statistics().predictions;
        bool first = true;
        for (unsigned i = 0; i < 100; ++i)
        {
            test.m_sample.timestamp_sample += formal_eskf::px4::profile::input_period_us;
            test.tick();
            auto const emitted = session.m_imu_history.emitted();
            if (first && emitted != nullptr)
            {
                first = false;
                expect(emitted->start_time_us == before.m_group.start_time_us && emitted->samples > before.samples() &&
                           emitted->time_us - emitted->start_time_us == emitted->samples * 4000,
                       "first post-event emission includes the pending real inputs exactly once");
            }
            expect(!session.fault() && session.fusion_time_us() == session.output_predictor().fusion_time_us() &&
                       session.fusion_time_us() == session.imu_history().fusion_time_us(),
                   "actual Run retains exact feedback/acknowledgment pairing after reset or rebase");
        }
        expect(!first && session.statistics().predictions > predictions + 20 &&
                   session.resets().position_count == std::uint8_t(reset_count + 1),
               "continued fusion never replays the navigation reset or discards partial input");
#else
        expect(false, "partial-group test requires the compiled accumulator");
#endif
    }

    static void origin_transaction()
    {
        InsSessionTest test;
        test.warmup(); // Several wraps of both retained IMU/output histories.
        auto & f = test.m_filter;
        f.m_session.m_sensor_positions.imu_b = FormalEskf::vector3(0.3, -0.2, 0.1);
        constexpr double latitude = 47.403742, longitude = 8.549594, height = 655.;
        auto const old_basis = oracle_ned(47.397742, 8.545594);
        auto const new_basis = oracle_ned(latitude, longitude);
        auto const old_ecef = oracle_ecef(47.397742, 8.545594, 535.);
        auto const new_ecef = oracle_ecef(latitude, longitude, height);
        matrix::Vector3<double> const position = old_basis * (new_ecef - old_ecef);
        auto const next_position = FormalEskf::vector3(position(0), position(1), position(2));
        auto const translation = next_position - f.m_session.m_state.p_n;
        f.m_session.m_state.p_n = next_position;
        expect(f.m_session.m_output.apply_reset({}, {}, translation), "move a physical trajectory before the event");

        // Current output is a different point and epoch from the selected delayed origin.
        expect(f.m_session.m_output.apply_reset({}, {}, FormalEskf::vector3(2., -1., 0.4)), "distinct output point");

        auto const before = f.m_session.body_output();
        auto const old_state = f.m_session.m_state;
        auto const old_P = f.m_session.m_covariance;
        auto const before_output = f.m_session.m_output.current();
        auto const resets = f.m_session.m_resets;
        auto const origin = f.m_session.m_origin;
        auto const heading = f.m_session.m_magnetic.heading.state();
        auto const heading_acceleration = f.m_session.m_magnetic.heading.m_acceleration;
        auto const height_history = object_bytes(f.m_session.m_height_aiding);
        auto const vertical_health = object_bytes(f.m_session.m_vertical_health);
        auto const tilt = f.m_session.m_tilt_alignment.aligned();
        auto const bias = f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).bias;
        auto const imu_entries = f.m_session.m_imu_history.entries();
        auto const output_entries = f.m_session.m_output.entries();
        auto const gps_epoch = f.m_session.m_gnss.sample_time_us;
        auto const datum_epoch = f.m_session.m_height_datum.time_us();
        auto const corrections = f.m_session.m_gnss.corrections;
        auto const reference = f.m_session.m_magnetic_model.reference_id();
        auto const raw_imu = object_bytes(f.m_session.m_imu_history);
        auto const queued = object_bytes(f.m_session.m_observations);
        auto const history = f.m_session.m_output.m_history.m_samples;
        auto const history_count = f.m_session.m_output.m_history.entries();
        auto const history_length = f.m_session.m_output.m_history.get_length();
        auto const history_oldest = f.m_session.m_output.m_history.get_oldest_index();
        auto const gravity = f.m_session.m_parameters.gravity_n;
        expect(history_count == history_length && f.m_session.statistics().predictions > 10 * history_length &&
                   f.m_session.m_observations.m_gnss.entries() > 0 &&
                   f.m_session.m_observations.m_magnetic.entries() > 0 &&
                   f.m_session.m_observations.m_barometer.entries() > 0,
               "wrapped histories and all three pending sensor queues make preservation non-vacuous");
        expect(request_origin(f) == formal_eskf::Status::success, "prepare and commit live owner transaction");

        auto const after = f.m_session.body_output();
        expect(before.status == formal_eskf::Status::success && after.status == formal_eskf::Status::success &&
                   formal_eskf::linalg::max_abs(after.position_n - before.position_n) < 2e-6 &&
                   formal_eskf::linalg::max_abs(after.velocity_n - before.velocity_n) < 1e-10 &&
                   formal_eskf::linalg::max_abs(after.q_nb.coefficients() - before.q_nb.coefficients()) < 1e-12 &&
                   std::abs(after.geographic.height_ellipsoid_m - before.geographic.height_ellipsoid_m) < 2e-7,
               "frozen physical body point, velocity and attitude survive internal migration");

        auto const setpoint = FormalEskf::vector3(1300., 900., -150.);
        expect(formal_eskf::linalg::max_abs((setpoint - after.position_n) - (setpoint - before.position_n)) < 2e-6,
               "unchanged PX4 controller setpoint retains the same position error");
        expect(formal_eskf::linalg::norm(f.m_session.m_state.p_n) < 2e-7 &&
                   formal_eskf::linalg::norm(f.m_session.m_output.current().p_n) > 1. &&
                   f.m_session.m_output.current().time_us == before_output.time_us &&
                   f.m_session.m_time_us < before_output.time_us,
               "origin uses delayed IMU position, not the newer output or terrain");
        expect(f.m_session.m_navigation_frame.generation() == 1 && f.m_session.m_origin.time_us == origin.time_us &&
                   f.m_session.m_origin.altitude_msl_m == origin.altitude_msl_m &&
                   f.m_session.m_origin.projection.latitude_deg() == origin.projection.latitude_deg() &&
                   f.m_session.m_resets.position_count == resets.position_count &&
                   f.m_session.m_resets.height_count == resets.height_count &&
                   f.m_session.m_resets.velocity_count == resets.velocity_count &&
                   f.m_session.m_resets.attitude_count == resets.attitude_count &&
                   same_bits(f.m_session.m_resets.position_delta, resets.position_delta) &&
                   same_bits(f.m_session.m_resets.attitude_delta.coefficients(), resets.attitude_delta.coefficients()),
               "internal event preserves publication reference and every reset notification");
        expect(
            f.m_session.m_imu_history.entries() == imu_entries && f.m_session.m_output.entries() == output_entries &&
                f.m_session.m_gnss.sample_time_us == gps_epoch && f.m_session.m_height_datum.time_us() == datum_epoch &&
                f.m_session.m_gnss.corrections == corrections &&
                f.m_session.m_magnetic_model.reference_id() == reference &&
                f.m_session.m_magnetic.heading.state().consistent == heading.consistent &&
                f.m_session.m_tilt_alignment.aligned() == tilt &&
                f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).bias.value ==
                    bias.value &&
                same_bits(f.m_session.m_state.b_a, old_state.b_a) && same_bits(f.m_session.m_state.b_g, old_state.b_g),
            "migration neither consumes samples nor refreshes source health, alignment or body bias history");

        auto const rotation = new_basis * old_basis.transpose();
        matrix::Vector3<double> const offset = new_basis * (old_ecef - new_ecef);
        matrix::SquareMatrix<double, 15> J;
        J.setIdentity();
        matrix::SquareMatrix<double, 15> prior_covariance;
        for (std::size_t row = 0; row < 15; ++row)
        {
            for (std::size_t column = 0; column < 15; ++column)
            {
                prior_covariance(row, column) = old_P(row, column);
            }
        }
        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t column = 0; column < 3; ++column)
            {
                J(row, column) = J(3 + row, 3 + column) = rotation(row, column);
            }
        }
        expect(std::abs(old_P(0, 3)) + std::abs(old_P(3, 9)) > 1e-8,
               "full covariance oracle has nonzero cross-block input");
        auto const expected_P = J * prior_covariance * J.transpose();
        for (std::size_t row = 0; row < 15; ++row)
        {
            for (std::size_t column = 0; column < 15; ++column)
            {
                expect(std::abs(f.m_session.covariance()(row, column) - expected_P(row, column)) < 1e-10,
                       "independent known-origin bases transport every covariance coefficient");
            }
        }
        auto const & rebased = f.m_session.m_output.m_history;
        auto index = history_oldest;
        for (std::size_t count = 0; count < history_count; ++count)
        {
            auto const & old = history[index];
            auto const & actual = rebased[index];
            matrix::Vector3<double> const old_p(old.p_n(0), old.p_n(1), old.p_n(2));
            matrix::Vector3<double> const old_v(old.v_n(0), old.v_n(1), old.v_n(2));
            matrix::Vector3<double> const expected_p = rotation * old_p + offset;
            matrix::Vector3<double> const expected_v = rotation * old_v;
            auto const oq = old.q_nb.coefficients();
            auto const aq = actual.q_nb.coefficients();
            matrix::Dcm<double> const old_R(matrix::Quaternion<double>(oq(0), oq(1), oq(2), oq(3)));
            matrix::Dcm<double> const actual_R(matrix::Quaternion<double>(aq(0), aq(1), aq(2), aq(3)));
            expect(actual.time_us == old.time_us && actual.start_time_us == old.start_time_us &&
                       actual.angular_period_us == old.angular_period_us,
                   "every retained interval keeps its original timestamps and period");
            for (std::size_t row = 0; row < 3; ++row)
            {
                expect(std::abs(actual.p_n(row) - expected_p(row)) < 2e-7 &&
                           std::abs(actual.v_n(row) - expected_v(row)) < 1e-10,
                       "every occupied predictor slot is transformed once without losing intervening motion");
                for (std::size_t column = 0; column < 3; ++column)
                {
                    expect(std::abs(actual_R(row, column) - (rotation * old_R)(row, column)) < 1e-12,
                           "every retained attitude preserves its physical orientation");
                }
            }
            index = (index + 1) % history_length;
        }
        matrix::Vector3<double> const force(heading_acceleration(0), heading_acceleration(1), heading_acceleration(2));
        matrix::Vector3<double> const transformed_force = rotation * force;
        expect(force.norm() > 1., "nonzero force history distinguishes retained and rotated LPF state");
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            expect(std::abs(f.m_session.m_magnetic.heading.m_acceleration(axis) - transformed_force(axis)) < 1e-12,
                   "heading LPF reexpresses the complete retained force in the new frame");
        }
        expect(!f.m_session.m_magnetic.heading.state().innovation_valid &&
                   !f.m_session.m_magnetic.heading.state().observable &&
                   f.m_session.m_magnetic.heading.m_heading_seed_pending &&
                   object_bytes(f.m_session.m_height_aiding) == height_history &&
                   object_bytes(f.m_session.m_vertical_health) == vertical_health,
               "coordinate change invalidates scalar heading history without rewriting height or health evidence");
        expect(rebased.get_oldest_index() == history_oldest && object_bytes(f.m_session.m_imu_history) == raw_imu &&
                   object_bytes(f.m_session.m_observations) == queued,
               "raw IMU and queued sensor/context payloads, ordering and watermarks remain untouched");
        expect(same_bits(gravity, f.m_session.m_parameters.gravity_n) && gravity(0) == 0 && gravity(1) == 0 &&
                   gravity(2) == f.m_session.m_output.m_parameters.gravity_m_s2 &&
                   std::abs(rotation(0, 2) * gravity(2)) > 1e-6,
               "new NED keeps the configured vertical gravity, distinct from rotating the old gravity vector");

        auto const predictions = f.m_session.m_statistics.predictions;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(!f.m_session.m_fault && f.m_session.m_statistics.predictions == predictions + 1 &&
                   f.m_session.m_navigation_frame.generation() == 1 &&
                   f.m_session.m_imu_history.fusion_time_us() == f.m_session.m_time_us &&
                   f.m_session.m_output.fusion_time_us() == f.m_session.m_time_us,
               "actual Run continues after the event without requesting a redundant migration");

        // A new estimator tick permits new height/source feedback; no same-tick replay.
        f.m_session.m_time_us += 4000;
        // Return the receiver to the moved frame's physical estimate, then force normal recovery.
        formal_eskf::geodesy::GeodeticPosition point;
        expect(f.m_session.m_navigation_frame.geographic(f.m_session.m_state.p_n, point) ==
                   formal_eskf::Status::success,
               "receiver physical estimate");

        f.m_session.m_gnss.input.sample.latitude_deg = point.latitude_deg;
        f.m_session.m_gnss.input.sample.longitude_deg = point.longitude_deg;
        f.m_session.m_gnss.input.sample.altitude_ellipsoid_m = point.height_ellipsoid_m;
        expect(f.m_session.m_height_datum.to_msl(point.height_ellipsoid_m,
                                                 f.m_session.m_gnss.input.sample.altitude_msl_m) ==
                   formal_eskf::Status::success,
               "receiver height datum");

        f.m_session.m_gnss.input.time_us = f.m_session.m_time_us;
        f.m_session.m_gnss.sample = {f.m_session.m_time_us, formal_eskf::runtime::GnssQualityDecision::accepted};
        f.m_session.m_gnss.lifecycle.reset();
        f.m_session.fuse_gps({});
        f.update_innovations();
        f.m_session.fuse_height(test.navigation_receipt());
        f.update_innovations();
        expect(!f.m_session.m_fault && f.m_session.m_gnss.lifecycle.state().horizontal_position.active &&
                   f.m_session.m_gnss.lifecycle.state().velocity.active,
               "post-event actual GNSS recovery and geographic height remain usable");
    }

    enum class OriginFailure
    {
        state,
        history,
        covariance,
        heading,
        tilt,
        output
    };

    static void origin_failure(OriginFailure fault)
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        f.m_session.m_state.p_n(0) += 600.;
        auto const epoch = f.m_session.m_output.current().time_us;
        auto const main = f.m_session.frame_admission(f.m_session.state().p_n, f.m_session.state().v_n, epoch);
        auto const current =
            f.m_session.frame_admission(f.m_session.m_output.current().p_n, f.m_session.m_output.current().v_n, epoch);
        expect(main.within_domain && current.within_domain && main.datum_usable && current.datum_usable &&
                   f.m_session.m_output.fusion_time_us() == f.m_session.fusion_time_us() &&
                   f.m_session.imu_history().fusion_time_us() == f.m_session.fusion_time_us(),
               "candidate failures start inside coordinate/datum admission at a completed fusion boundary");
        auto & history = f.m_session.m_output.m_history;
        auto const last = (history.get_oldest_index() + history.entries() - 1) % history.get_length();
        auto const saved_last = history[last];
        if (fault == OriginFailure::state)
        {
            // Deliberately corrupted owned prior; no production API creates this quaternion.
            f.m_session.m_state.q_nb = FormalEskf::quaternion_type(0., 0., 0., 0.);
        }
        else if (fault == OriginFailure::history)
        {
            expect(history.entries() > 2, "late-entry failure follows multiple valid retained samples");
            history[last].v_n(1) = NAN;
        }
        else if (fault == OriginFailure::covariance)
        {
            f.m_session.m_covariance(0, 0) = -1.;
        }
        else if (fault == OriginFailure::heading)
        {
            expect(f.m_session.m_magnetic.heading.update_acceleration(FormalEskf::vector3(0., 0., 1e200), 1.) ==
                       formal_eskf::Status::success,
                   "finite Down-only history can overflow when rotated");
        }
        else if (fault == OriginFailure::tilt)
        {
            f.m_session.m_covariance(6, 6) = f.m_session.m_covariance(7, 7) = f.m_session.m_covariance(8, 8) = 1e308;
        }
        else
        {
            // Inject a corrupted retained diagnostic into this non-const owned object.
            auto & error =
                const_cast<FormalEskf::output_predictor_type::TrackingError &>(f.m_session.m_output.tracking_error());
            error.velocity_n = FormalEskf::vector3(1.7976931348623157e308, 0., -1.7976931348623157e308);
        }

        auto const prior = f.m_session.m_state;
        auto const P = f.m_session.m_covariance;
        auto const output = f.m_session.m_output.current();
        auto const heading = f.m_session.m_magnetic.heading.state();
        auto const reference = f.m_session.m_origin;
        auto const generation = f.m_session.m_navigation_frame.generation();
        auto const gps = f.m_session.m_gnss.sample_time_us;
        auto const raw_imu = object_bytes(f.m_session.m_imu_history);
        auto const queued = object_bytes(f.m_session.m_observations);
        auto const prior_history = object_bytes(history);
        auto const prior_heading = object_bytes(f.m_session.m_magnetic.heading);
        auto const prior_tilt = object_bytes(f.m_session.m_tilt_alignment);
        auto const resets = object_bytes(f.m_session.m_resets);
        auto const expected = fault == OriginFailure::state        ? formal_eskf::Status::invalid_quaternion_norm
                              : fault == OriginFailure::covariance ? formal_eskf::Status::domain_error
                                                                   : formal_eskf::Status::non_finite_result;
        auto const status = request_origin(f);
        expect(status == expected, "failure identifies the intended candidate operation, not an earlier guard");
        expect(
            status != formal_eskf::Status::success && !f.m_session.m_fault &&
                f.m_session.m_navigation_frame.generation() == generation &&
                same_bits(f.m_session.m_state.p_n, prior.p_n) &&
                same_bits(f.m_session.m_state.q_nb.coefficients(), prior.q_nb.coefficients()) &&
                same_bits(f.m_session.m_covariance, P) && same_bits(f.m_session.m_output.current().p_n, output.p_n) &&
                f.m_session.m_output.current().time_us == output.time_us && f.m_session.m_gnss.sample_time_us == gps &&
                f.m_session.m_magnetic.heading.state().innovation_valid == heading.innovation_valid &&
                f.m_session.m_magnetic.heading.state().consistent == heading.consistent &&
                f.m_session.m_origin.time_us == reference.time_us && same_bits(f.m_session.m_state.v_n, prior.v_n) &&
                same_bits(f.m_session.m_state.b_a, prior.b_a) && same_bits(f.m_session.m_state.b_g, prior.b_g) &&
                same_bits(f.m_session.m_output.current().v_n, output.v_n) &&
                same_bits(f.m_session.m_output.current().q_nb.coefficients(), output.q_nb.coefficients()) &&
                object_bytes(f.m_session.m_imu_history) == raw_imu &&
                object_bytes(f.m_session.m_observations) == queued && object_bytes(history) == prior_history &&
                object_bytes(f.m_session.m_magnetic.heading) == prior_heading &&
                object_bytes(f.m_session.m_tilt_alignment) == prior_tilt &&
                object_bytes(f.m_session.m_resets) == resets,
            "failure at each prepared owner preserves the whole pre-event bundle without faulting completed fusion");
        if (fault == OriginFailure::history)
        {
            auto const first = history.get_oldest_index();
            expect(!same_bits(f.m_session.m_output.m_staged[first].p_n, history[first].p_n),
                   "late failure actually follows preparation of earlier scratch slots");
            history[last] = saved_last;
            expect(request_origin(f) == formal_eskf::Status::success &&
                       f.m_session.m_navigation_frame.generation() == generation + 1 &&
                       object_bytes(f.m_session.m_imu_history) == raw_imu &&
                       object_bytes(f.m_session.m_observations) == queued,
                   "repairing the single corrupt input permits retry from the intact committed bundle");
        }
    }

    static void origin_consumer_continuity()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        session.m_sensor_positions.imu_b = FormalEskf::vector3(.3, -.2, .1);
        test.move_origin_estimate(FormalEskf::vector3(600., 300., -12.));
        expect(session.reset_output({}, {}, FormalEskf::vector3(.4, -.2, .1),
                                    {.horizontal_position = true, .height_count = 1}),
               "real output-reset record precedes the coordinate-only events");
        auto const imu = FormalEskf::decode_imu(test.m_sample).mean_rates();
        f.m_last_output = session.output_predictor().current().time_us - 10000;
        f.publish(imu);
        vehicle_local_position_s before{};
        vehicle_global_position_s global_before{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &before);
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global_before);
        MulticopterPositionControl controller;
        trajectory_setpoint_s setpoint{};
        controller.adjustSetpointForEKFResets(before, setpoint); // Consume the preceding real reset once.
        setpoint.timestamp = before.timestamp - 1;
        setpoint.position[0] = 700.f;
        setpoint.position[1] = 400.f;
        setpoint.position[2] = -20.f;
        setpoint.velocity[0] = 1.f;
        setpoint.velocity[1] = -2.f;
        setpoint.velocity[2] = .3f;
        setpoint.yaw = .2f;
        auto const prior_setpoint = object_bytes(setpoint);
        auto const resets = object_bytes(session.resets());
        auto const generation = session.navigation_frame().generation();
        for (unsigned event = 0; event < 3; ++event)
        {
            if (event != 0)
            {
                // A distinct delayed prior selects another valid origin; the newer
                // physical output is deliberately frozen for the interface oracle.
                session.m_state.p_n = session.m_state.p_n + FormalEskf::vector3(100., 50., 0.);
            }
            expect(request_origin(f) == formal_eskf::Status::success &&
                       session.navigation_frame().generation() == generation + event + 1,
                   "each explicit completed-epoch transaction actually changes the working frame");
            f.m_last_output = session.output_predictor().current().time_us - 10000;
            ++clock_us;
            f.publish(imu);
            vehicle_local_position_s local{};
            vehicle_global_position_s global{};
            vehicle_odometry_s odometry{};
            orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
            orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
            orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
            controller.adjustSetpointForEKFResets(local, setpoint);
            expect(object_bytes(setpoint) == prior_setpoint && object_bytes(session.resets()) == resets,
                   "actual pinned controller does not adjust an older setpoint for internal migration");
            expect(local.timestamp == clock_us && local.timestamp_sample == before.timestamp_sample &&
                       local.ref_timestamp == before.ref_timestamp && local.ref_lat == before.ref_lat &&
                       local.ref_lon == before.ref_lon && local.ref_alt == before.ref_alt &&
                       global.lat_lon_reset_counter == global_before.lat_lon_reset_counter &&
                       global.alt_reset_counter == global_before.alt_reset_counter &&
                       odometry.reset_counter == session.resets().odometry_count,
                   "new delivery retains public reference, sample epoch and genuine reset counters");
            std::array const old_position{before.x, before.y, before.z};
            std::array const new_position{local.x, local.y, local.z};
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                double const ulp = double(std::nextafter(old_position[axis], INFINITY) - old_position[axis]);
                double const old_error = double(setpoint.position[axis]) - double(old_position[axis]);
                double const new_error = double(setpoint.position[axis]) - double(new_position[axis]);
                expect(std::abs(new_error - old_error) <= 2e-6 + ulp && odometry.position[axis] == new_position[axis],
                       "controller position error is continuous within frozen-point and one-ULP output budget");
            }
        }
    }

    static void origin_recovery_failure()
    {
        InsSessionTest test;
        test.m_latitude_deg = 85.; // Geometric fixture declares heading, as in automatic_origin.
        test.warmup();
        auto & f = test.m_filter;
        auto & session = f.m_session;
        auto controls = session.gnss_controls();
        controls.fusion.horizontal_position = controls.fusion.height = false;
        controls.fusion.velocity = true;
        expect(session.configure_gnss(controls), "retain velocity aiding while separating the position prior");
        test.move_origin_estimate(FormalEskf::vector3(0., 600., 0.));
        test.m_send_gps = true;
        session.m_gnss.lifecycle.reset(); // Declared inactive lifecycle; the real producer must perform recovery.
        session.m_navigation_frame.m_generation = UINT64_MAX; // Exhaustion fails only candidate frame preparation.
        auto const reset_count = session.resets().velocity_count;
        auto const attempts = session.statistics().rejections;
        auto const progress = session.m_gnss.corrections;
        auto const initial_time = session.fusion_time_us();
        auto const & pending = session.m_observations.m_gnss;
        expect(pending.entries() > 0 && pending.get_oldest().time_us > initial_time,
               "a real pending GNSS sample determines the next recovery opportunity");
        auto const steps = (pending.get_oldest().time_us - initial_time + 3999) / 4000;
        auto const recovery_epoch = initial_time + steps * 4000;
        // A prior failed attempt's ordinary retry hold expires on that tick.
        // Do not clear the hold on each Run or manufacture a fusion receipt.
        session.m_origin_control.attempt_time_us = recovery_epoch - session.m_settings.origin.retry_interval_us;
        bool observed = false;
        for (unsigned tick = 0; tick < 100 && !observed; ++tick)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            observed = session.resets().velocity_count != reset_count;
        }
        expect(observed && !session.fault() && session.fusion_time_us() > initial_time &&
                   session.m_gnss.corrections == progress && session.gnss_state().lifecycle.state().velocity.active &&
                   session.m_velocity_seed_time_us == session.fusion_time_us() &&
                   session.gnss_state().lifecycle.state().velocity.last_reset_time_us == session.fusion_time_us() &&
                   session.m_gnss.sample.quality == formal_eskf::runtime::GnssQualityDecision::accepted,
               "real Run consumes qualified retained GNSS and commits a velocity-recovery reset");
        expect(session.statistics().rejections > attempts && session.navigation_frame().generation() == UINT64_MAX &&
                   session.origin_control().attempt_time_us == session.fusion_time_us() &&
                   session.fusion_time_us() == recovery_epoch && session.origin_control().success_time_us == 0 &&
                   session.resets().velocity_count == std::uint8_t(reset_count + 1),
               "same-tick failed coordinate candidate cannot erase or duplicate the preceding genuine reset");
        auto const receipt = session.resets().velocity_count;
        session.m_navigation_frame.m_generation = 0;
        expect(request_origin(f) == formal_eskf::Status::success && session.navigation_frame().generation() == 1 &&
                   session.resets().velocity_count == receipt && !session.fault(),
               "explicit retry of the repaired candidate commits without replaying successful aiding");
    }

    void move_origin_estimate(FormalEskf::vector3_type const & shift)
    {
        auto & f = m_filter;
        f.m_session.m_state.p_n = f.m_session.m_state.p_n + shift;
        expect(f.m_session.m_output.apply_reset({}, {}, shift), "move physical estimate for policy scenario");

        formal_eskf::geodesy::GeodeticPosition geographic;
        expect(f.m_session.m_navigation_frame.geographic(f.m_session.m_state.p_n, geographic) ==
                   formal_eskf::Status::success,
               "resolve new receiver point for admitted datum");
        expect(
            f.m_session.update_height_datum(f.m_session.m_output.current().time_us, geographic,
                                            geographic.height_ellipsoid_m - f.m_session.m_height_datum.separation_m()),
            "accepted paired datum follows the synthetic moving receiver");

        m_send_gps = false; // Do not introduce an unrelated jump back to the fixture's stationary receiver.
    }

    static void origin_admission()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto const epoch = f.m_session.m_output.current().time_us;
        auto const zero = FormalEskf::vector3(0., 0., 0.);
        for (auto distance : {999.999, 1000., 2000., 2000.001})
        {
            auto const admission = f.m_session.frame_admission(FormalEskf::vector3(distance, 0., 0.), zero, epoch);
            expect(admission.within_domain && admission.request == (distance >= 1000.) &&
                       admission.within_frame == (distance <= 2000.),
                   "horizontal soft and hard thresholds have inclusive boundaries");
        }

        auto const datum_epoch = f.m_session.m_height_datum.time_us();
        expect(f.m_session.frame_admission(zero, zero, datum_epoch + 30000000U).datum_usable &&
                   !f.m_session.frame_admission(zero, zero, datum_epoch + 30000001U).datum_usable &&
                   !f.m_session.frame_admission(zero, zero, datum_epoch - 1).datum_usable,
               "datum age admits the boundary and rejects stale or future samples");
        expect(f.m_session.frame_admission(zero, FormalEskf::vector3(100., 0., 0.), epoch).within_domain &&
                   !f.m_session.frame_admission(zero, FormalEskf::vector3(100.001, 0., 0.), epoch).within_domain &&
                   !f.m_session.frame_admission(zero, FormalEskf::vector3(NAN, 0., 0.), epoch).within_domain &&
                   !f.m_session.frame_admission(FormalEskf::vector3(NAN, 0., 0.), zero, epoch).within_domain,
               "speed and invalid geometry cannot qualify navigation");
        expect(f.m_session.frame_admission(FormalEskf::vector3(999., 0., 0.), zero, epoch).datum_usable &&
                   !f.m_session.frame_admission(FormalEskf::vector3(1001., 0., 0.), zero, epoch).datum_usable,
               "held datum has a physical-distance boundary independent of the moving origin");

        auto const datum = f.m_session.m_height_datum;
        expect(!f.m_session.update_height_datum(epoch + 1, {NAN, 0., 500.}, 450.) &&
                   f.m_session.m_height_datum.time_us() == datum.time_us() &&
                   f.m_session.frame_admission(zero, zero, epoch).datum_usable,
               "invalid paired geography preserves both separation and its location");

        // Independent physical coordinates exercise geography, rather than calling the predicate on invented angles.
        for (auto height : {-1001., -999., 9999., 10001.})
        {
            auto const physical = oracle_ecef(47.397742, 8.545594, height);
            FormalEskf::vector3_type position;
            expect(f.m_session.m_navigation_frame.working().ecef_to_ned(
                       FormalEskf::vector3(physical(0), physical(1), physical(2)), position) ==
                       formal_eskf::Status::success,
                   "height boundary physical point");
            expect(f.m_session.frame_admission(position, zero, epoch).within_domain ==
                       (height > -1000. && height < 10000.),
                   "ellipsoidal height envelope is distinct from MSL altitude");
        }

        f.m_session.m_navigation_frame = {};
        expect(f.m_session.m_navigation_frame.initialize({85., 0., 535.}) == formal_eskf::Status::success,
               "high-latitude frame");

        auto const east = f.m_session.frame_admission(FormalEskf::vector3(0., 600., 0.), zero, epoch);
        auto const far = f.m_session.frame_admission(FormalEskf::vector3(0., 1100., 0.), zero, epoch);
        expect(east.within_domain && east.request && east.within_frame && far.request && !far.within_frame,
               "full North convergence triggers below one kilometre and enforces its own hard limit");
        expect(!f.m_session.frame_admission(FormalEskf::vector3(100., 0., 0.), zero, epoch).within_domain,
               "crossing the admitted latitude boundary revokes admission");

        // At the equator, zero/east-free coordinates isolate the exact radial
        // height edge without latitude-dependent inverse-geodesy roundoff.
        for (double boundary : {-1000., 10000.})
        {
            f.m_session.m_navigation_frame = {};
            expect(f.m_session.m_navigation_frame.initialize({0., 0., boundary}) == formal_eskf::Status::success,
                   "equatorial height-boundary frame");
            for (double change : {-.001, 0., .001})
            {
                auto const edge = f.m_session.frame_admission(FormalEskf::vector3(0., 0., -change), zero, epoch);
                expect(edge.within_domain == (boundary + change >= -1000. && boundary + change <= 10000.),
                       "height admits exact closed boundaries and rejects the outward millimetre");
            }
        }
    }

    static void automatic_origin(bool high_latitude)
    {
        InsSessionTest test;
        if (high_latitude)
        {
            test.m_latitude_deg = 85.;
            test.m_longitude_deg = 179.999;
        }

        test.warmup();
        auto & f = test.m_filter;
        auto const reference = f.m_session.m_origin;
        auto const shift = high_latitude ? FormalEskf::vector3(0., 600., 0.) : FormalEskf::vector3(1001., 0., 0.);
        test.move_origin_estimate(shift);
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(!f.m_session.m_fault && f.m_session.m_navigation_frame.generation() == 1 &&
                   f.m_session.m_origin_control.success_time_us == f.m_session.m_time_us &&
                   f.m_session.output_validity(clock_us).navigation,
               "production Run automatically rebases at the completed delayed epoch");

        FormalEskf::Diagnostics diagnostics;
        expect(f.read_diagnostics(diagnostics) && diagnostics.origin_generation == 1 &&
                   diagnostics.origin_success_us == f.m_session.m_time_us &&
                   diagnostics.origin_attempt_us == f.m_session.m_time_us,
               "status snapshot identifies the committed frame and its actual attempt/success epoch");

        auto const first_time = f.m_session.m_origin_control.success_time_us;
        test.move_origin_estimate(shift);
        for (unsigned i = 0; i < 249; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        expect(!f.m_session.m_fault && f.m_session.m_navigation_frame.generation() == 1,
               "repeated soft-limit requests do not bypass successful-event dwell");

        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(!f.m_session.m_fault && f.m_session.m_navigation_frame.generation() == 2 &&
                   f.m_session.m_origin_control.success_time_us - first_time == 1000000U &&
                   f.m_session.m_origin.time_us == reference.time_us &&
                   f.m_session.m_origin.altitude_msl_m == reference.altitude_msl_m,
               "dwell expires exactly once, with fixed publication reference preserved");

        auto const generation = f.m_session.m_navigation_frame.generation();
        auto const updates = f.m_session.m_gnss.corrections;
        f.m_session.update_origin();
        expect(f.m_session.m_navigation_frame.generation() == generation && f.m_session.m_gnss.corrections == updates,
               "same-epoch policy call neither repeats migration nor consumes aiding");
    }

    static void origin_retry()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        test.move_origin_estimate(FormalEskf::vector3(1001., 0., 0.));
        auto const P = f.m_session.m_covariance;
        f.m_session.m_covariance(0, 0) = NAN;
        auto const rejected = f.m_session.m_statistics.rejections;
        f.m_session.update_origin();
        expect(!f.m_session.m_fault && f.m_session.m_navigation_frame.generation() == 0 &&
                   f.m_session.m_statistics.rejections == rejected + 1 &&
                   f.m_session.m_origin_control.attempt_time_us == f.m_session.m_time_us &&
                   f.m_session.m_origin_control.success_time_us == 0,
               "failed candidate records one retry epoch and preserves the old frame");

        f.m_session.m_covariance = P;
        f.m_session.update_origin();
        expect(f.m_session.m_navigation_frame.generation() == 0 && f.m_session.m_statistics.rejections == rejected + 1,
               "same-epoch retry is suppressed even when the failed input is repaired");

        auto const failed_time = f.m_session.m_origin_control.attempt_time_us;
        for (unsigned i = 0; i < 249; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        expect(!f.m_session.m_fault && f.m_session.m_navigation_frame.generation() == 0,
               "old admitted frame continues through the bounded retry interval");

        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(!f.m_session.m_fault && f.m_session.m_navigation_frame.generation() == 1 &&
                   f.m_session.m_origin_control.success_time_us - failed_time == 1000000U,
               "production callback retries successfully at the exact interval boundary");
    }

    static void origin_unavailable()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        test.move_origin_estimate(FormalEskf::vector3(2100., 0., 0.));
        f.m_session.m_origin_control.attempt_time_us =
            f.m_session.m_time_us; // Previous failure is still in retry hold.
        auto const before = f.m_session.m_state;
        f.m_session.update_origin();
        auto const validity = f.m_session.output_validity(clock_us);
        expect(validity.healthy && !validity.navigation && !validity.gps && !validity.height && !f.m_session.m_fault &&
                   same_bits(before.p_n, f.m_session.m_state.p_n),
               "hard-limit overrun reports navigation unavailable without a numerical fault or partial event");

        f.m_last_output = 0;
        f.publish({});
        f.publish_status(clock_us);
        vehicle_local_position_s local{};
        vehicle_global_position_s global{};
        vehicle_odometry_s odometry{};
        estimator_status_s status{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local);
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global);
        orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry);
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        expect(!local.xy_valid && !local.z_valid && !local.v_xy_valid && !local.v_z_valid && !global.lat_lon_valid &&
                   !global.alt_valid && std::isnan(odometry.position[0]) && std::isnan(odometry.velocity[0]) &&
                   odometry.quality == -1 && (status.solution_status_flags & 0x33eU) == 0,
               "all navigation consumers see unavailable capability, including odometry without validity flags");

        f.m_session.m_origin_control.attempt_time_us = 0;
        f.m_session.update_origin();
        expect(!f.m_session.m_fault && f.m_session.m_navigation_frame.generation() == 1 &&
                   f.m_session.output_validity(clock_us).navigation,
               "successful coordinate recovery restores geometry admission without inventing sensor success");

        auto const epoch = f.m_session.m_output.current().time_us;
        formal_eskf::geodesy::GeodeticPosition geographic;
        expect(f.m_session.m_navigation_frame.geographic(f.m_session.m_state.p_n, geographic) ==
                   formal_eskf::Status::success,
               "datum expiry location");

        f.m_session.m_height_datum.reset();
        expect(f.m_session.update_height_datum(epoch - 30000001U, geographic, geographic.height_ellipsoid_m - 47.),
               "install an expired held pair");

        f.m_session.m_origin_control = {f.m_session.m_origin_control.datum_frame, 0, 0};
        auto const generation = f.m_session.m_navigation_frame.generation();
        f.m_session.update_origin();
        expect(f.m_session.output_validity(clock_us).navigation &&
                   !f.m_session.capabilities(clock_us).msl_altitude.available &&
                   f.m_session.m_navigation_frame.generation() == generation &&
                   f.m_session.m_origin_control.attempt_time_us == 0 && !f.m_session.m_fault,
               "expired datum prevents MSL/rebase but retains independently supported ellipsoid navigation");
        expect(f.m_session.update_height_datum(epoch, geographic, geographic.height_ellipsoid_m - 47.) &&
                   f.m_session.output_validity(clock_us).navigation,
               "a real admitted pair restores datum availability independently of frame generation");
        expect(f.m_session.m_output.apply_reset({}, {}, FormalEskf::vector3(3000., 0., 0.)),
               "newer output outside hard frame");
        expect(!f.m_session.output_validity(clock_us).navigation && request_origin(f) != formal_eskf::Status::success &&
                   f.m_session.m_navigation_frame.generation() == generation,
               "zero delayed position cannot conceal an out-of-envelope current output");
    }

    static void origin_current_span()
    {
        InsSessionTest test;
        test.m_latitude_deg = 85.;
        test.warmup();
        auto & f = test.m_filter;
        f.m_session.m_state.p_n = FormalEskf::vector3(0., 600., 0.);
        expect(f.m_session.m_output.apply_reset({}, {}, FormalEskf::vector3(0., -600., 0.)), "opposite newer point");

        auto const before = f.m_session.m_state;
        auto const output = f.m_session.m_output.current();
        auto const main = f.m_session.frame_admission(f.m_session.m_state.p_n, f.m_session.m_state.v_n, output.time_us);
        auto const current = f.m_session.frame_admission(output.p_n, output.v_n, output.time_us);
        expect(main.within_frame && current.within_frame && main.datum_usable && current.datum_usable,
               "both endpoints are individually admitted in the old frame");
        expect(request_origin(f) == formal_eskf::Status::domain_error &&
                   f.m_session.m_navigation_frame.generation() == 0 && same_bits(before.p_n, f.m_session.m_state.p_n) &&
                   same_bits(output.p_n, f.m_session.m_output.current().p_n) && !f.m_session.m_fault,
               "candidate is rejected if the new delayed origin leaves current output beyond the angular limit");
    }

    static void origin_benchmark()
    {
        std::int32_t const delay = 239; // Maximum admitted history length for this profile.
        expect(param_set_no_notification(param_find("FESKF_DELAY_MS"), &delay) == 0, "benchmark maximum delay");

        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        constexpr std::size_t count = 512;
        std::array<double, count> migration_us{}, publication_us{};
        auto const translation = FormalEskf::vector3(600., 100., 0.);
        auto const length = f.m_session.m_output.entries();
        auto const generation = f.m_session.m_navigation_frame.generation();
        expect(length == 64U, "origin benchmark starts with all 64 retained output entries");
        for (std::size_t i = 0; i < count; ++i)
        {
            auto const shift = translation * (i % 2 == 0 ? 1. : -1.);
            f.m_session.m_state.p_n = f.m_session.m_state.p_n + shift;
            expect(f.m_session.m_output.apply_reset({}, {}, shift), "benchmark physical displacement");

            auto const start = std::chrono::steady_clock::now();
            auto const status = request_origin(f);
            auto const changed = std::chrono::steady_clock::now();
            auto const output = f.m_session.body_output();
            auto const end = std::chrono::steady_clock::now();
            expect(status == formal_eskf::Status::success && output.status == formal_eskf::Status::success,
                   "benchmark executes successful production transaction and publication conversion");
            expect(f.m_session.m_navigation_frame.generation() == generation + i + 1U &&
                       f.m_session.m_output.entries() == length,
                   "each timed migration commits exactly once and preserves the full output history");

            migration_us[i] = std::chrono::duration<double, std::micro>(changed - start).count();
            publication_us[i] = std::chrono::duration<double, std::micro>(end - changed).count();
        }

        std::sort(migration_us.begin(), migration_us.end());
        std::sort(publication_us.begin(), publication_us.end());
        std::printf(
            "Origin benchmark: samples=%zu retained=%zu module_bytes=%zu frame_bytes=%zu predictor_bytes=%zu "
            "history_bytes=%zu\n",
            count, length, sizeof(FormalEskf), sizeof(f.m_session.m_navigation_frame), sizeof(f.m_session.m_output),
            sizeof(f.m_session.m_output) + sizeof(f.m_session.m_imu_history) + sizeof(f.m_session.m_observations));
        std::printf("Migration us: median=%.3f p99=%.3f max=%.3f\n", migration_us[count / 2],
                    migration_us[count * 99 / 100], migration_us.back());
        std::printf("Publication geometry us: median=%.3f p99=%.3f max=%.3f\n", publication_us[count / 2],
                    publication_us[count * 99 / 100], publication_us.back());
    }

    static void timing_parameters()
    {
        InsSessionTest test;

        struct Setting
        {
            char const * name;
            std::int32_t rejected;
        };

        for (auto const & setting :
             {Setting{"FESKF_DT_US", 10000}, Setting{"FESKF_DELAY_MS", 240}, Setting{"FESKF_GPS_DLY", -1},
              Setting{"FESKF_MAG_DLY", 101}, Setting{"FESKF_BARO_DLY", 101}})
        {
            auto const handle = param_find(setting.name);
            std::int32_t saved{};
            expect(param_get(handle, &saved) == 0, "timing parameter is present in the PX4 parameter table");

            param_set_no_notification(handle, &setting.rejected);
            expect(!test.m_filter.init(), "unsupported timing combination prevents callback startup");

            param_set_no_notification(handle, &saved);
            expect(test.m_filter.init(), "restoring timing parameters restores startup");
        }

        auto const handle = param_find("FESKF_DELAY_MS");
        std::int32_t maximum = 239;
        param_set_no_notification(handle, &maximum);
        expect(test.m_filter.init() && test.m_filter.m_session.m_imu_history.configuration().imu_length == 64 &&
                   test.m_filter.m_session.m_height_aiding.barometer_warmup_samples() == 60 &&
                   test.m_filter.m_session.m_ground_effect.length() ==
                       (formal_eskf::px4::profile::height::ground_effect_enabled ? 60U : 0U),
               "239 ms / 4 ms requires 60 warmup events, independently of 64 reserved history slots");

        std::int32_t normal = 200;
        param_set_no_notification(handle, &normal);
        expect(test.m_filter.init() && test.m_filter.m_session.m_height_aiding.barometer_warmup_samples() == 50 &&
                   test.m_filter.m_session.m_ground_effect.length() ==
                       (formal_eskf::px4::profile::height::ground_effect_enabled ? 50U : 0U),
               "restore default 200 ms / 4 ms warmup count before initialization");

        test.warmup();
        param_set_no_notification(handle, &maximum);
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(!test.m_filter.m_session.m_fault &&
                   test.m_filter.m_session.m_imu_history.configuration().imu_length == 54 &&
                   test.m_filter.m_session.m_height_aiding.barometer_warmup_samples() == 50 &&
                   test.m_filter.m_session.m_ground_effect.length() ==
                       (formal_eskf::px4::profile::height::ground_effect_enabled ? 50U : 0U) &&
                   test.m_filter.m_session.m_output.current().time_us - test.m_filter.m_session.m_time_us == 212000U,
               "running parameter changes cannot resize or retime histories");

        param_set_no_notification(handle, &normal);
    }

    static void delayed_heading_reset()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto const counter = f.m_session.m_resets.attitude_count;
        f.m_session.m_heading_aligned = false;
        for (unsigned i = 0; i < 20 && f.m_session.m_resets.attitude_count == counter; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        vehicle_attitude_s attitude{};
        orb_copy(ORB_ID(vehicle_attitude), test.m_outputs[0], &attitude);
        FormalEskf::quaternion_type before;
        expect(formal_eskf::succeeded(FormalEskf::quaternion_type::from_coefficients(
                   attitude.q[0], attitude.q[1], attitude.q[2], attitude.q[3], 1e-6, before)),
               "fast-phase attitude is a valid pre-reset output");

        auto const transformed = f.m_session.m_resets.attitude_delta * before;
        expect(!f.m_session.m_fault && f.m_session.m_resets.attitude_count == std::uint8_t(counter + 1) &&
                   attitude.quat_reset_counter == counter &&
                   formal_eskf::linalg::norm(transformed.coefficients() -
                                             f.m_session.m_output.current().q_nb.coefficients()) < 1e-6,
               "qualified delayed heading reset applies the common rotation after the already-published fast attitude");

        test.m_sample.timestamp_sample += 4000;
        test.tick();
        orb_copy(ORB_ID(vehicle_attitude), test.m_outputs[0], &attitude);
        expect(!f.m_session.m_fault && attitude.quat_reset_counter == std::uint8_t(counter + 1) &&
                   f.m_session.m_resets.attitude_count == attitude.quat_reset_counter,
               "the next attitude carries the reset exactly once; ordinary feedback does not reset again");
    }

    static void delayed_source_changes()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        auto const gnss_generation = f.m_session.m_observations.gnss_generation();
        auto const magnetic_generation = f.m_session.m_observations.magnetic_generation();
        auto const barometer_generation = f.m_session.m_observations.barometer_generation();
        auto const gps_progress = f.m_session.m_gnss.lifecycle.state().velocity.last_fuse_time_us;
        auto const mag_corrections = f.m_session.m_magnetic.corrections;
        // Both switches arrive before either can reach the delayed horizon.
        ++test.m_gps_device;
        ++test.m_mag_device;
        ++test.m_baro_device;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        --test.m_gps_device;
        --test.m_mag_device;
        --test.m_baro_device;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        test.m_gps_velocity_valid = false;
        auto const validity = f.m_session.output_validity(clock_us);
        expect(!f.m_session.m_fault && validity.gps && !validity.magnetic && !validity.barometer &&
                   f.m_session.m_observations.gnss_generation() == gnss_generation &&
                   f.m_session.m_observations.magnetic_generation() == magnetic_generation + 2 &&
                   f.m_session.m_observations.barometer_generation() == barometer_generation + 2,
               "raw magnetic/barometer handoff invalidates immediately; selected GNSS stream stays continuous");

        for (unsigned i = 0; i < 75; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }

        expect(!f.m_session.m_fault && f.m_session.m_gnss.generation == gnss_generation &&
                   f.m_session.m_gnss.quality_result.qualified &&
                   f.m_session.m_magnetic.generation == magnetic_generation + 2 &&
                   !f.m_session.m_magnetic.lifecycle.state().active &&
                   f.m_session.m_magnetic.corrections == mag_corrections &&
                   f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::barometer).generation ==
                       barometer_generation + 2,
               "selected GNSS remains qualified while raw magnetic and barometer generations restart");
        expect(f.m_session.output_validity(clock_us).gps_height &&
                   f.m_session.m_height_aiding.session(FormalEskf::height_type::Source::gnss).generation ==
                       gnss_generation,
               "same-stream invalid velocity does not immediately discard recent qualified height activity");
        expect(f.m_session.m_gnss.lifecycle.state().velocity.last_fuse_time_us >= gps_progress,
               "valid queued data from the same stream may finish before invalid replacement samples arrive");
        auto const drained_progress = f.m_session.m_gnss.lifecycle.state().velocity.last_fuse_time_us;
        for (unsigned i = 0; i < 100; ++i)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        expect(f.m_session.m_gnss.lifecycle.state().velocity.last_fuse_time_us == drained_progress,
               "invalid selected velocity cannot refresh progress after older valid samples have drained");
        expect(!std::isnan(f.m_velocity_ratios[0].filtered) && std::isnan(f.m_magnetic_ratios[0].filtered),
               "selected GNSS retains diagnostics while raw magnetic handoff clears old-generation summaries");

        auto const rejected = f.m_session.m_statistics.arrival_rejections;
        auto const fusion_time = f.m_session.m_time_us;
        auto gps = f.m_gps;
        gps.timestamp_sample = clock_us + 1;
        gps.device_id = 0;
        test.m_gps_pub.publish(gps);
        f.Run();
        expect(f.m_session.m_statistics.arrival_rejections == rejected + 1 &&
                   f.m_session.m_observations.gnss_generation() == gnss_generation &&
                   f.m_session.m_observations.gnss_source().device_id == 201 && f.m_session.m_time_us == fusion_time,
               "future-clock source invalidation is rejected without revoking trusted source identity or advancing "
               "fusion");

        gps.timestamp_sample = f.m_gps.timestamp_sample - 2;
        test.m_gps_pub.publish(gps);
        f.Run();
        expect(f.m_session.m_statistics.arrival_rejections == rejected + 2 &&
                   f.m_session.m_observations.gnss_generation() == gnss_generation,
               "out-of-order source data cannot retroactively switch the selected generation");
    }

    static void delayed_resets_and_failure()
    {
        InsSessionTest test;
        test.warmup();
        auto & f = test.m_filter;
        // Force legitimate reacquisition actions through the existing controller;
        // keep the live output history, then inspect the main reset transforms.
        f.m_session.m_gnss.lifecycle.reset();
        f.m_session.m_gnss.input.time_us = f.m_session.m_time_us;
        f.m_session.m_gnss.input.sample.velocity_n = FormalEskf::vector3(1., 2., 3.);
        f.m_session.m_gnss.input.sample.latitude_deg += 0.00001;
        f.m_session.m_gnss.sample = {f.m_session.m_time_us, formal_eskf::runtime::GnssQualityDecision::accepted};
        auto const before = f.m_session.m_output.current();
        auto const before_body = f.m_session.body_output();
        auto const main_before = f.m_session.m_state;
        auto const position_counter = f.m_session.m_resets.position_count;
        auto const velocity_counter = f.m_session.m_resets.velocity_count;
        f.m_session.fuse_gps({});
        f.update_innovations();
        expect(!f.m_session.m_fault && f.m_session.m_resets.position_count == std::uint8_t(position_counter + 1) &&
                   f.m_session.m_resets.velocity_count == std::uint8_t(velocity_counter + 2) &&
                   formal_eskf::linalg::norm(f.m_session.m_resets.velocity_delta -
                                             (f.m_session.body_output().velocity_n - before_body.velocity_n)) < 1e-10,
               "velocity reset and position-induced geographic basis change both report actual output deltas");
        expect(formal_eskf::linalg::norm((f.m_session.m_output.current().v_n - before.v_n) -
                                         (f.m_session.m_state.v_n - main_before.v_n)) < 1e-12 &&
                   formal_eskf::linalg::norm((f.m_session.m_output.current().p_n - before.p_n) -
                                             (f.m_session.m_state.p_n - main_before.p_n)) < 1e-12 &&
                   f.m_session.m_output.current().time_us == before.time_us,
               "GNSS reset translates the current output by the main delta without retiming it");

        // Failure in delayed covariance occurs after the current attitude phase.
        auto const output_epoch = f.m_session.m_output.current().time_us;
        auto const fusion_epoch = f.m_session.m_time_us;
        auto const last_navigation = f.m_last_output;
        vehicle_local_position_s local_before{}, local_after{};
        vehicle_global_position_s global_before{}, global_after{};
        vehicle_odometry_s odometry_before{}, odometry_after{};
        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local_before);
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global_before);
        orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry_before);
        f.m_session.m_covariance(0, 0) = std::numeric_limits<double>::quiet_NaN();
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        vehicle_attitude_s attitude{};
        orb_copy(ORB_ID(vehicle_attitude), test.m_outputs[0], &attitude);
        expect(f.m_session.m_fault && attitude.timestamp_sample == output_epoch + 4000U &&
                   f.m_session.m_time_us == fusion_epoch && f.m_last_output == last_navigation,
               "fast attitude retains its current epoch when subsequent delayed prediction fails; no navigation is "
               "published");

        orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local_after);
        orb_copy(ORB_ID(vehicle_global_position), test.m_outputs[2], &global_after);
        orb_copy(ORB_ID(vehicle_odometry), test.m_outputs[3], &odometry_after);
        expect(local_before.timestamp != 0 && global_before.timestamp != 0 && odometry_before.timestamp != 0 &&
                   local_after.timestamp == local_before.timestamp &&
                   global_after.timestamp == global_before.timestamp &&
                   odometry_after.timestamp == odometry_before.timestamp &&
                   odometry_after.timestamp_sample == odometry_before.timestamp_sample,
               "actual navigation topics retain earlier publication epochs, never the failed callback's new epoch");
        auto const current_attitude_time = attitude.timestamp_sample;
        auto const errors = f.m_session.statistics().errors;
        f.publish_status(clock_us);
        estimator_status_s status{};
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        expect((status.solution_status_flags & 0x3fU) == 0 && !f.m_session.output_validity(clock_us).healthy,
               "status revokes capability without pretending an already delivered attitude can be rolled back");
        for (unsigned tick = 0; tick < 30; ++tick)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        orb_copy(ORB_ID(vehicle_attitude), test.m_outputs[0], &attitude);
        expect(attitude.timestamp_sample == current_attitude_time && f.m_last_output == last_navigation &&
                   f.m_session.statistics().errors == errors && f.m_session.fault(),
               "later valid input cannot republish stale estimates or recount the terminal failure");
    }

    static void alignment_interval_admission()
    {
        InsSessionTest test;
        for (std::uint32_t period : {0U, 3799U, 4201U, 50000U})
        {
            test.m_sample.timestamp_sample += 4000;
            test.m_sample.delta_angle_dt = period;
            test.tick();
            expect(!test.m_filter.m_session.m_initialized && !test.m_filter.m_session.m_fault &&
                       test.m_filter.m_session.m_time_us == 0 && !test.m_filter.m_session.m_startup.ready(),
                   "alignment rejects unsupported IMU periods before accumulation or seeding");
        }

        test.m_sample.delta_angle_dt = 4000;
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(test.m_filter.m_session.initialized() && !test.m_filter.m_session.m_fault,
               "valid profile input can begin alignment after rejected pre-start samples");
    }

    static void startup_parameters()
    {
        InsSessionTest test;
        auto const gravity = param_find("FESKF_GRAV_EN");
        auto const source = param_find("FESKF_DECL_TYPE");
        auto const declination = param_find("FESKF_MAG_DECL");
        std::int32_t saved_gravity{}, saved_source{};
        float saved_declination{};
        expect(param_get(gravity, &saved_gravity) == 0 && param_get(source, &saved_source) == 0 &&
                   param_get(declination, &saved_declination) == 0,
               "read actual PX4 startup settings");

        std::int32_t invalid_gravity = -1;
        param_set_no_notification(gravity, &invalid_gravity);
        expect(!test.m_filter.init(), "invalid gravity selection prevents startup");

        std::int32_t disabled_gravity = 0;
        std::int32_t invalid_source = 4;
        param_set_no_notification(gravity, &disabled_gravity);
        param_set_no_notification(source, &invalid_source);
        expect(!test.m_filter.init() && !test.m_filter.m_session.m_gravity_enabled,
               "declination rejection preserves the preceding gravity setting assignment");

        param_set_no_notification(source, &saved_source);
        float invalid_declination = std::numeric_limits<float>::quiet_NaN();
        param_set_no_notification(declination, &invalid_declination);
        expect(!test.m_filter.init(), "non-finite saved declination prevents startup");

        invalid_declination = 181.f;
        param_set_no_notification(declination, &invalid_declination);
        expect(!test.m_filter.init(), "out-of-range saved declination prevents startup");

        param_set_no_notification(gravity, &saved_gravity);
        param_set_no_notification(source, &saved_source);
        param_set_no_notification(declination, &saved_declination);
        expect(test.m_filter.init(), "restored PX4 settings permit startup");

        test.snapshot("startup-parameters");
    }

    static void admission()
    {
        enum class Input
        {
            duplicate,
            zero_angle_period,
            long_angle_period,
            zero_velocity_period,
            short_velocity_period,
            gyro_clipping,
            clipping_bits,
            acceleration_clipping
        };
        for (auto scenario :
             {Input::duplicate, Input::zero_angle_period, Input::long_angle_period, Input::zero_velocity_period,
              Input::short_velocity_period, Input::gyro_clipping, Input::clipping_bits, Input::acceleration_clipping})
        {
            InsSessionTest test;
            test.warmup();
            auto const fusion_time = test.m_filter.m_session.m_time_us;
            auto const output_time = test.m_filter.m_session.m_output.current().time_us;
            if (scenario != Input::duplicate)
            {
                test.m_sample.timestamp_sample += 4000U;
            }

            switch (scenario)
            {
            case Input::duplicate:
                break; // Duplicate endpoint.
            case Input::zero_angle_period:
                test.m_sample.delta_angle_dt = 0;
                break;
            case Input::long_angle_period:
                test.m_sample.delta_angle_dt = 4201;
                break;
            case Input::zero_velocity_period:
                test.m_sample.delta_velocity_dt = 0;
                break;
            case Input::short_velocity_period:
                test.m_sample.delta_velocity_dt = 3799;
                break;
            case Input::gyro_clipping:
                test.m_sample.delta_angle_clipping = 1;
                break;
            case Input::clipping_bits:
                test.m_sample.delta_velocity_clipping = 8;
                break;
            case Input::acceleration_clipping:
                test.m_sample.delta_velocity_clipping = 1;
                break;
            }

            test.tick();
            bool const accepted = scenario == Input::acceleration_clipping;
            expect(test.m_filter.m_session.m_fault != accepted,
                   "invalid initialized IMU faults; supported acceleration clipping is admitted");
            expect(test.m_filter.m_session.m_time_us == fusion_time + (accepted ? 4000 : 0) &&
                       test.m_filter.m_session.m_output.current().time_us == output_time + (accepted ? 4000 : 0),
                   "admission faults preserve both horizons; accepted input advances each exactly once");
        }
    }

    static void gaps_and_periods()
    {
        InsSessionTest test;
        test.warmup();
        test.m_sample.timestamp_sample += 4200U;
        test.tick();
        expect(!test.m_filter.m_session.m_fault && test.m_filter.m_session.m_statistics.gaps == 0U,
               "200 us positive gap is tolerated without synthetic prediction");

        test.m_sample.timestamp_sample += 4201U;
        test.tick();
        expect(!test.m_filter.m_session.m_fault &&
                   test.m_filter.m_session.m_imu_history.latest()->hold_period_us == 201U,
               "201 us positive gap is retained for identical output/main propagation");

        test.m_sample.timestamp_sample += 3800U;
        test.tick();
        expect(!test.m_filter.m_session.m_fault, "minus 200 us overlap is accepted");

        test.m_sample.timestamp_sample += 4000U;
        test.m_sample.delta_velocity_dt = 4200U;
        test.m_sample.delta_angle[0] = 0.00004f;
        test.m_sample.delta_angle[1] = -0.00008f;
        test.m_sample.delta_angle[2] = 0.00012f;
        test.m_sample.delta_velocity[0] = 0.0002f;
        test.m_sample.delta_velocity[1] = -0.0003f;
        test.m_sample.delta_velocity[2] = static_cast<float>(-9.80665 * 0.0042);
        test.tick();
        expect(!test.m_filter.m_session.m_fault &&
                   test.m_filter.m_session.m_imu_history.latest()->sample.mean_rates().specific_force_b(2U) ==
                       static_cast<double>(test.m_sample.delta_velocity[2]) / (4200. * 1e-6),
               "IMU conversion uses the acceleration integration period independently");
        expect(test.m_filter.m_session.m_imu_history.latest()->sample.mean_rates().angular_rate_b(0U) ==
                   static_cast<double>(test.m_sample.delta_angle[0]) / (4000. * 1e-6),
               "nonzero angular increment uses the gyro integration period");

        for (std::size_t axis = 0U; axis < 3U; ++axis)
        {
            expect(test.m_filter.m_session.m_imu_history.latest()->sample.mean_rates().specific_force_b(axis) ==
                           static_cast<double>(test.m_sample.delta_velocity[axis]) / (4200. * 1e-6) &&
                       test.m_filter.m_session.m_imu_history.latest()->sample.mean_rates().angular_rate_b(axis) ==
                           static_cast<double>(test.m_sample.delta_angle[axis]) / (4000. * 1e-6),
                   "input conversion preserves every FRD axis, sign and independent measured period");
        }

        test.snapshot("periods");
        test.m_sample.timestamp_sample += 5000U;
        test.m_sample.delta_velocity_dt = 4000U;
        test.m_sample.delta_angle[0] = 0.f;
        test.m_sample.delta_angle[1] = 0.f;
        test.m_sample.delta_angle[2] = 0.f;
        test.m_sample.delta_velocity[0] = 0.f;
        test.m_sample.delta_velocity[1] = 0.f;
        test.m_sample.delta_velocity[2] = static_cast<float>(-9.80665 * 0.004);
        test.tick();
        expect(!test.m_filter.m_session.m_fault &&
                   test.m_filter.m_session.m_imu_history.latest()->hold_period_us == 1000U,
               "gap with distinct previous and current rates is retained");

        test.snapshot("held-measured-rate");
        auto const predictions = test.m_filter.m_session.m_statistics.predictions;
        for (unsigned i = 0; i < 54; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        expect(!test.m_filter.m_session.m_fault && test.m_filter.m_session.m_statistics.gaps == 2U &&
                   test.m_filter.m_session.m_statistics.predictions == predictions + 54U &&
                   test.m_filter.m_session.m_output.ready(),
               "retained held segments reach the main filter exactly once while matching current-output history");

        auto const horizon = test.m_filter.m_session.m_time_us;
        auto const count = publications;
        clock_us += 100000U;
        test.m_filter.Run();
        test.capture_outputs();
        expect(test.m_filter.m_session.m_time_us == horizon && publications == count + 3U,
               "watchdog publishes status without an IMU prediction or estimate publication");

        test.snapshot("watchdog");
    }

    static void interval_boundaries()
    {
        InsSessionTest test;
        test.warmup();
        for (std::uint32_t period : {3800U, 4200U})
        {
            auto const predictions = test.m_filter.m_session.m_statistics.predictions;
            test.m_sample.timestamp_sample += period;
            test.m_sample.delta_angle_dt = period;
            test.m_sample.delta_velocity_dt = period;
            test.m_sample.delta_velocity[2] = static_cast<float>(-9.80665 * static_cast<double>(period) * 1e-6);
            test.tick();
            expect(!test.m_filter.m_session.m_fault &&
                       test.m_filter.m_session.m_statistics.predictions == predictions + 1U &&
                       test.m_filter.m_session.m_imu_history.latest_time_us() == test.m_sample.timestamp_sample,
                   "profile minimum/maximum intervals advance one delayed step without a synthetic gap");
            expect(test.m_filter.m_session.m_statistics.gaps == 0U,
                   "matching elapsed and measured periods need no gap hold");

            test.snapshot("interval-boundary");
        }
    }

    // TC-R-NAV-RATE-01/02/05: actual adapter with controlled uORB and wall clock.
    static void direct_rate_profile()
    {
        namespace profile = formal_eskf::px4::profile;
        std::int32_t const period = profile::input_period_us;
        expect(param_set_no_notification(param_find("FESKF_DT_US"), &period) == 0, "select compiled direct period");
        InsSessionTest test;
        test.m_sample.delta_angle_dt = static_cast<std::uint16_t>(period);
        test.m_sample.delta_velocity_dt = static_cast<std::uint16_t>(period);
        test.m_sample.delta_velocity[2] = float(-9.80665 * period * 1e-6);
        auto & session = test.m_filter.m_session;
        auto const length = session.imu_history().configuration().imu_length;
        auto const rate = 1000000U / profile::input_period_us;
        for (unsigned i = 0; i < 34 * rate; ++i)
        {
            test.m_sample.timestamp_sample += static_cast<std::uint64_t>(period);
            auto const predictions = session.statistics().predictions;
            test.tick();
            expect(!session.fault() && session.output_predictor().current().time_us == test.m_sample.timestamp_sample,
                   "Run consumes every real input at the configured current-output rate");
            if (i > length)
            {
                expect(session.statistics().predictions == predictions + 1,
                       "each eligible direct input runs one full delayed prediction");
            }
        }
        vehicle_local_position_s local{};
        expect(orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local) == 0 && local.xy_valid &&
                   local.v_xy_valid && local.timestamp_sample <= test.m_sample.timestamp_sample &&
                   test.m_sample.timestamp_sample - local.timestamp_sample < 10000,
               "actual local publication retains navigation cadence and current output epoch");
        expect(session.gnss_state().quality_result.qualified && session.gravity().corrections > 0,
               "actual quality hold and gravity fusion operate at the selected rate");
        std::printf("Direct %u Hz: session=%zu module=%zu budget=%zu bytes; host fixture, target acceptance pending\n",
                    rate, sizeof(FormalEskf::session_type), sizeof(FormalEskf), profile::module_budget_bytes);
    }

    // TC-R-GNSS-CONTROL-05 / 07: actual parameters, uORB, Run and publications.
    static void gnss_controls()
    {
        InsSessionTest test;
        auto advance = [&](unsigned count)
        {
            for (unsigned i = 0; i < count; ++i)
            {
                test.m_sample.timestamp_sample += 4000;
                test.tick();
            }
        };
        uORB::Publication<parameter_update_s> notification{ORB_ID(parameter_update)};
        auto request = [&](int32_t fusion, int32_t checks)
        {
            expect(param_set_no_notification(param_find("FESKF_GPS_CTRL"), &fusion) == 0 &&
                       param_set_no_notification(param_find("FESKF_GPS_CHECK"), &checks) == 0,
                   "write complete requested parameter pair");
            parameter_update_s event{};
            event.timestamp = clock_us;
            expect(notification.publish(event), "real parameter update notification");
        };
        request(4, 1023);
        advance(8500);
        auto & session = test.m_filter.m_session;
        vehicle_local_position_s local{};
        expect(orb_copy(ORB_ID(vehicle_local_position), test.m_outputs[1], &local) == 0 &&
                   local.timestamp_sample != 0 && local.v_xy_valid && local.v_z_valid && !local.xy_valid &&
                   !local.xy_global && !session.m_navigation_frame.initialized(),
               "velocity-only startup publishes usable velocity without a position anchor");

        request(7, 1023);
        advance(500);
        expect(session.m_navigation_frame.initialized() && session.m_gnss.quality_result.qualified,
               "enabling position attaches qualified GNSS navigation");
        auto const seed = session.m_seed_time_us;
        auto const configuration = session.configuration();
        expect(configuration.ready && configuration.frozen && configuration.id == ESKF_CFG_CONFIGURATION_ID &&
                   configuration.id != 0,
               "compiled package identity reaches the accepted session");
        for (int32_t mask = 0; mask < 8; ++mask)
        {
            auto const previous = session.configuration();
            request(mask, 1023);
            advance(500);
            auto const accepted = session.configuration();
            expect(accepted.id == previous.id && accepted.controls_revision == previous.controls_revision + 1 &&
                       accepted.controls_after_fusion_us >= previous.controls_after_fusion_us &&
                       accepted.controls_after_fusion_us <= session.diagnostics(clock_us).completed_fusion_us,
                   "live requested pair has a distinct receipt at an actual completed event");
            auto const controls = session.gnss_controls();
            expect(controls.fusion.horizontal_position == bool(mask & 1) && controls.fusion.height == bool(mask & 2) &&
                       controls.fusion.velocity == bool(mask & 4),
                   "Run applies independent live selectors");
            estimator_status_flags_s flags{};
            orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
            expect(flags.cs_gnss_pos == bool(mask & 1) && flags.cs_gnss_vel == bool(mask & 4) &&
                       flags.cs_gps_hgt == bool(mask & 2),
                   "published control flags reflect actual selected aiding");
            expect(session.m_seed_time_us == seed && !session.fault(), "live masks do not restart navigation");
        }
        for (unsigned bit = 0; bit < 10; ++bit)
        {
            request(7, int32_t(1U << bit));
            advance(1);
            auto const c = session.gnss_controls().checks;
            std::array const actual{
                c.satellites,       c.pdop,           c.horizontal_accuracy, c.vertical_accuracy, c.speed_accuracy,
                c.horizontal_drift, c.vertical_drift, c.horizontal_speed,    c.vertical_speed,    c.spoofed};
            for (unsigned i = 0; i < actual.size(); ++i)
            {
                expect(actual[i] == (i == bit), "each serialized quality bit selects the independently named check");
            }
        }
        auto const phase = session.m_phase;
        session.m_phase = FormalEskf::session_type::Phase::fusion_completion;
        request(0, 0);
        test.m_filter.refresh_gnss_controls();
        expect(test.m_filter.m_gnss_controls_pending && session.gnss_controls().fusion.any(),
               "adapter retains requested pair while owner boundary is unavailable");
        session.m_phase = phase;
        test.m_filter.refresh_gnss_controls();
        expect(!test.m_filter.m_gnss_controls_pending && !session.gnss_controls().fusion.any(),
               "deferred pair applies once at the completed boundary");
        request(7, 1023);
        advance(500);

        auto const generation = session.m_observations.gnss_generation();
        for (unsigned device : {202U, 0U, 201U})
        {
            test.m_gps_device = device;
            auto const updates = session.m_gnss.corrections;
            advance(100);
            expect(session.m_observations.gnss_generation() == generation && session.m_gnss.quality_result.qualified &&
                       session.m_gnss.device_id == device && session.m_gnss.corrections > updates,
                   "upstream A/B/blend/A keeps logical generation and actual fusion");
        }
        for (auto pair : {std::array<int32_t, 2>{8, 1023}, {-1, 0}, {7, 1024}, {7, -1}})
        {
            auto const rejected = test.m_filter.m_gnss_control_rejections;
            request(pair[0], pair[1]);
            advance(1);
            expect(test.m_filter.m_gnss_control_rejections == rejected + 1 &&
                       session.gnss_controls().fusion.horizontal_position && session.gnss_controls().fusion.height &&
                       session.gnss_controls().fusion.velocity,
                   "invalid complete request preserves effective pair");
        }
        request(7, 1023); // Restore global fixture parameters for later scenarios.
        advance(1);
    }

    static void input_decoding()
    {
        vehicle_imu_s imu{};
        imu.timestamp = 9000000;
        imu.timestamp_sample = 8000000;
        imu.delta_angle_dt = 3800;
        imu.delta_velocity_dt = 4200;
        imu.accel_device_id = 41;
        imu.gyro_device_id = 43;
        imu.accel_calibration_count = 17;
        imu.gyro_calibration_count = 19;
        imu.delta_velocity_clipping = 5;
        for (unsigned i = 0; i < 3; ++i)
        {
            imu.delta_angle[i] = float(i + 1) * .125f;
            imu.delta_velocity[i] = -float(i + 1) * .25f;
        }

        auto const decoded = FormalEskf::decode_imu(imu);
        expect(decoded.time_us == 8000000 && decoded.angular_period_us == 3800 &&
                   decoded.acceleration_period_us == 4200 && decoded.source.accelerometer_id == 41 &&
                   decoded.source.gyroscope_id == 43 && decoded.source.accelerometer_calibration == 17 &&
                   decoded.source.gyroscope_calibration == 19 && decoded.accelerometer_clipping == 5 &&
                   decoded.gyroscope_clipping == 0,
               "IMU decoding preserves sample epoch, independent periods and source/calibration provenance");

        for (unsigned i = 0; i < 3; ++i)
        {
            expect(decoded.delta_angle_b(i) == double(imu.delta_angle[i]) &&
                       decoded.delta_velocity_b(i) == double(imu.delta_velocity[i]),
                   "already calibrated body-FRD increments preserve every axis and sign without a second rotation");
        }

        imu.timestamp_sample = 0;
        expect(FormalEskf::decode_imu(imu).time_us == 0,
               "missing IMU sample time cannot fall back to publication time");

        sensor_gps_s gps{};
        gps.timestamp = 9000000;
        gps.timestamp_sample = 8001000;
        gps.latitude_deg = 25.125;
        gps.longitude_deg = -121.5;
        gps.altitude_ellipsoid_m = 135;
        gps.altitude_msl_m = 88;
        gps.vel_n_m_s = 1.25f;
        gps.vel_e_m_s = -2.5f;
        gps.vel_d_m_s = .125f;
        auto const missing = FormalEskf::decode_gnss(gps);
        expect(missing.stamp.source.device_id == 0,
               "unavailable/blended GNSS identity is not replaced by a fabricated ID");

        gps.device_id = 201;
        auto const g = FormalEskf::decode_gnss(gps);
        expect(g.stamp.time_us == 8001000 && g.stamp.source.device_id == 201 && g.latitude_deg == 25.125 &&
                   g.longitude_deg == -121.5 && g.altitude_ellipsoid_m == 135 && g.altitude_msl_m == 88 &&
                   g.velocity_n(0) == 1.25 && g.velocity_n(1) == -2.5 && g.velocity_n(2) == .125,
               "GNSS keeps degrees, both metre datums and NED velocity without another time/frame conversion");

        vehicle_magnetometer_s magnetic{};
        magnetic.timestamp = 9000000;
        magnetic.timestamp_sample = 8002000;
        magnetic.device_id = 301;
        magnetic.calibration_count = 7;
        magnetic.magnetometer_ga[0] = .125f;
        magnetic.magnetometer_ga[1] = -.25f;
        magnetic.magnetometer_ga[2] = .5f;
        auto const m = FormalEskf::decode_magnetic(magnetic);
        expect(m.stamp.time_us == 8002000 && m.stamp.source.device_id == 301 && m.stamp.source.calibration_count == 7 &&
                   m.field_b(0) == 12.5 && m.field_b(1) == -25 && m.field_b(2) == 50,
               "magnetic body-FRD gauss converts exactly once to microtesla");

        vehicle_air_data_s barometer{};
        barometer.timestamp = 9000000;
        barometer.timestamp_sample = 8003000;
        barometer.baro_device_id = 401;
        barometer.calibration_count = 9;
        barometer.baro_alt_meter = 123.5f;
        auto const b = FormalEskf::decode_barometer(barometer);
        expect(
            b.stamp.time_us == 8003000 && b.stamp.source.device_id == 401 && b.stamp.source.calibration_count == 9 &&
                b.altitude_m == 123.5,
            "barometer preserves producer pressure altitude, sample epoch and calibration without re-deriving height");

        InsSessionTest run;
        run.tick();
        expect(run.m_filter.m_session.initialized(), "seed the actual callback before distinct clock fields");

        run.m_sample.timestamp_sample += 4000;
        run.m_sample.timestamp = run.m_sample.timestamp_sample + 500;
        clock_us = run.m_sample.timestamp_sample + 700;
        run.m_imu_pub.publish(run.m_sample);
        run.m_filter.Run();
        auto const & session = run.m_filter.m_session;
        expect(!session.fault() && session.imu_history().latest_time_us() == run.m_sample.timestamp_sample &&
                   session.output_predictor().current().time_us == run.m_sample.timestamp_sample,
               "actual Run preserves the measurement endpoint despite later publication and callback arrival");

        auto const accepted = session.imu_history().latest_time_us();
        run.m_sample.timestamp_sample = 0;
        run.m_sample.timestamp += 4000;
        clock_us += 4000;
        run.m_imu_pub.publish(run.m_sample);
        run.m_filter.Run();
        expect(session.fault() && session.imu_history().latest_time_us() == accepted,
               "actual Run cannot substitute a valid receipt/publication clock for missing measurement time");
    }

    static void imu_health_order()
    {
        InsSessionTest test;
        test.warmup();
        auto & session = test.m_filter.m_session;
        expect(!session.vertical_health().state().bad_vertical_acceleration,
               "independent real height sources begin without a held acceleration fault");
        test.m_landed = test.m_at_rest = false;
        test.m_armed = true;
        for (unsigned step = 0; step < 100; ++step)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        test.m_gps_altitude += 20.;
        test.m_baro_altitude += 20.f;
        bool detected = false;
        for (unsigned step = 0; step < 500 && !detected; ++step)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
            detected = session.vertical_health().state().bad_vertical_acceleration;
            expect(!session.fault(), "rejected height observations feed health without a terminal numerical fault");
        }
        expect(
            detected &&
                session.vertical_health().state().likelihood == FormalEskf::vertical_health_type::Likelihood::high &&
                session.bias_learning_result().bias_update.accelerometer == std::array<bool, 3>{true, true, true},
            "two actual positive height innovations detect falling after this horizon's preceding-fault permissions");
        test.m_sample.timestamp_sample += 4000;
        test.tick();
        expect(session.bias_learning_result().bias_update.accelerometer == std::array<bool, 3>{false, false, false} &&
                   session.bias_learning_result().bias_update.gyroscope == std::array<bool, 3>{true, true, true},
               "the next real horizon consumes the newly held fault and inhibits accel learning only");
        test.m_gps_altitude -= 20.;
        test.m_baro_altitude -= 20.f;
        for (unsigned step = 0; step < 1500; ++step)
        {
            test.m_sample.timestamp_sample += 4000;
            test.tick();
        }
        expect(!session.fault() && !session.vertical_health().state().bad_vertical_acceleration &&
                   session.bias_learning_result().bias_update.accelerometer == std::array<bool, 3>{true, true, true},
               "real source recovery expires the held fault and restores learning without restarting");
    }

    static void imu_source_continuation()
    {
        InsSessionTest test;
        test.warmup();
        auto & session = test.m_filter.m_session;
        auto const initial_source = session.imu_history().source();
        auto const initial_resets = session.resets();
        enum class Change
        {
            accel,
            gyro,
            both,
            accel_calibration,
            gyro_calibration,
            unchanged,
            return_to_initial
        };
        for (auto change : {Change::accel, Change::gyro, Change::both, Change::accel_calibration,
                            Change::gyro_calibration, Change::unchanged, Change::return_to_initial})
        {
            auto const old_source = session.imu_history().source();
            auto const old_event = session.imu_source_changes();
            auto const predictions = session.statistics().predictions;
            auto const old_epoch = session.fusion_time_us();
            switch (change)
            {
            case Change::accel:
                ++test.m_sample.accel_device_id;
                break;
            case Change::gyro:
                ++test.m_sample.gyro_device_id;
                break;
            case Change::both:
                ++test.m_sample.accel_device_id;
                ++test.m_sample.gyro_device_id;
                break;
            case Change::accel_calibration:
                ++test.m_sample.accel_calibration_count;
                break;
            case Change::gyro_calibration:
                ++test.m_sample.gyro_calibration_count;
                break;
            case Change::unchanged:
                break;
            case Change::return_to_initial:
                test.m_sample.accel_device_id = initial_source.accelerometer_id;
                test.m_sample.gyro_device_id = initial_source.gyroscope_id;
                test.m_sample.accel_calibration_count = initial_source.accelerometer_calibration;
                test.m_sample.gyro_calibration_count = initial_source.gyroscope_calibration;
                break;
            }

            test.m_sample.timestamp_sample += 4000U;
            test.tick(); // Actual Run: topic decoding, ingress reset, delayed fusion, feedback and publication.
            auto const & source = session.imu_history().source();
            bool const accel_changed = source.accelerometer_id != old_source.accelerometer_id ||
                                       source.accelerometer_calibration != old_source.accelerometer_calibration;
            bool const gyro_changed = source.gyroscope_id != old_source.gyroscope_id ||
                                      source.gyroscope_calibration != old_source.gyroscope_calibration;
            expect(!session.fault() && session.statistics().predictions == predictions + 1 &&
                       session.fusion_time_us() == old_epoch + 4000 &&
                       session.output_predictor().current().time_us == test.m_sample.timestamp_sample,
                   "IMU replacement keeps Run, retained delayed history and current output progressing");
            expect(source.accelerometer_id == test.m_sample.accel_device_id &&
                       source.gyroscope_id == test.m_sample.gyro_device_id &&
                       source.accelerometer_calibration == test.m_sample.accel_calibration_count &&
                       source.gyroscope_calibration == test.m_sample.gyro_calibration_count,
                   "adapter preserves both source IDs and calibration counters without a surrogate");

            auto const & event = session.imu_source_changes();
            expect(event.accelerometer_time_us ==
                           (accel_changed ? test.m_sample.timestamp_sample : old_event.accelerometer_time_us) &&
                       event.gyroscope_time_us ==
                           (gyro_changed ? test.m_sample.timestamp_sample : old_event.gyroscope_time_us),
                   "source change epochs identify accepted inputs, not delayed estimates or publication time");

            auto const & reset = session.resets();
            expect(reset.attitude_count == initial_resets.attitude_count &&
                       reset.position_count == initial_resets.position_count &&
                       reset.velocity_count == initial_resets.velocity_count &&
                       reset.height_count == initial_resets.height_count &&
                       reset.vertical_velocity_count == initial_resets.vertical_velocity_count &&
                       reset.odometry_count == initial_resets.odometry_count,
                   "source changes alone create no controller reset deltas/counters");

            test.m_filter.publish_status(clock_us);
            estimator_status_flags_s flags{};
            estimator_sensor_bias_s bias{};
            orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
            orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &bias);
            expect(flags.cs_tilt_align && bias.accel_device_id == source.accelerometer_id &&
                       bias.gyro_device_id == source.gyroscope_id,
                   "actual status and bias topics retain alignment and identify the new sensors");
        }

        for (unsigned i = 0; i < 100; ++i)
        {
            test.m_sample.timestamp_sample += 4000U;
            test.tick();
        }

        expect(!session.fault(), "ordinary callbacks drain all source transitions without restarting the session");
    }

    enum class Fault
    {
        non_finite,
        overlap,
        outage,
        prediction,
        quality
    };

    static void fault(Fault kind)
    {
        InsSessionTest test;
        test.warmup();
        auto const previous = test.m_filter.m_session.m_imu_history.latest_time_us();
        auto const predictions = test.m_filter.m_session.m_statistics.predictions;
        test.m_sample.timestamp_sample += 4000U;
        switch (kind)
        {
        case Fault::non_finite:
            test.m_sample.delta_angle[0] = std::numeric_limits<float>::infinity();
            break;
        case Fault::overlap:
            test.m_sample.timestamp_sample -= 201U;
            break;
        case Fault::outage:
            test.m_sample.timestamp_sample += 46001U;
            break;
        case Fault::prediction:
            test.m_filter.m_session.m_covariance(0U, 0U) = std::numeric_limits<double>::quiet_NaN();
            break;
        case Fault::quality:
            test.m_filter.m_session.m_gnss.quality_parameters.velocity_limit = std::numeric_limits<double>::quiet_NaN();
            break;
        }

        auto const fusion_before = test.m_filter.m_session.m_time_us;
        for (unsigned i = 0; i < 16 && !test.m_filter.m_session.m_fault; ++i)
        {
            test.tick();
            if (!test.m_filter.m_session.m_fault)
            {
                test.m_sample.timestamp_sample += 4000U;
            }
        }

        bool const delayed_failure = kind == Fault::prediction || kind == Fault::quality;
        expect(test.m_filter.m_session.m_fault, "numerical and timing failures latch a restart-required fault");

        test.m_filter.publish_status(clock_us);
        estimator_status_s status{};
        estimator_status_flags_s flags{};
        estimator_sensor_bias_s bias{};
        orb_copy(ORB_ID(estimator_status), test.m_outputs[4], &status);
        orb_copy(ORB_ID(estimator_status_flags), test.m_outputs[5], &flags);
        orb_copy(ORB_ID(estimator_sensor_bias), test.m_outputs[6], &bias);
        expect((status.solution_status_flags & 0x3fU) == 0 && !flags.cs_tilt_align && !bias.accel_bias_valid &&
                   !bias.gyro_bias_valid && status.filter_fault_flags == 0,
               "real numerical/history failures revoke capabilities without inventing an IMU sensor fault");
        expect(delayed_failure || (test.m_filter.m_session.m_time_us == fusion_before &&
                                   test.m_filter.m_session.m_imu_history.latest_time_us() == previous),
               "IMU admission faults cannot consume either horizon");

        auto const completed = test.m_filter.m_session.m_statistics.predictions;
        expect(delayed_failure || completed == predictions, "admission faults do not predict the main filter");

        test.snapshot("fault");
        test.m_sample.delta_angle[0] = 0.f;
        test.m_sample.timestamp_sample += 4000U;
        test.tick();
        expect(test.m_filter.m_session.m_fault && test.m_filter.m_session.m_statistics.predictions == completed,
               "a following valid sample does not clear a latched fault");

        test.snapshot("fault-latched");
    }

    static void portable_session_equivalence()
    {
        InsSessionTest test;
        using Session = FormalEskf::session_type;
        namespace profile = formal_eskf::px4::profile;
        Session direct{profile::session_parameters<Session>()};
        expect(direct.configure_timing(profile::history::parameters) && direct.configure_gravity(true) &&
                   direct.configure_magnetic({true, true, 0}) && direct.configure_sensor_positions({}),
               "standalone caller uses the same explicit module profile");

        bool equal = true;
        for (unsigned step = 0; step < 3800 && equal; ++step)
        {
            test.m_send_gps = step < 3200 || step >= 3300;
            if (step == 3400)
            {
                ++test.m_gps_device;
            }

            if (step == 3500)
            {
                ++test.m_mag_calibration;
            }

            if (step == 3700)
            {
                ++test.m_sample.accel_device_id;
            }

            if (step == 3750)
            {
                test.m_sample.delta_angle_clipping = 1;
            }

            test.m_sample.timestamp_sample += 4000;
            test.tick();
            // A standalone adapter consumes the same canonical decoded records,
            // without uORB, Run(), publication or any private numerical helper.
            auto & module = test.m_filter;
            auto const imu = FormalEskf::decode_imu(test.m_sample);
            auto const gnss = FormalEskf::decode_gnss(module.m_gps);
            auto const magnetic = FormalEskf::decode_magnetic(module.m_mag);
            auto const barometer = FormalEskf::decode_barometer(module.m_baro);
            bool const active = direct.initialized();
            direct.process_imu(imu, clock_us, {module.land_state(), module.vehicle_state()});
            (void)direct.take_innovations();
            if (active && !direct.fault())
            {
                if (test.m_send_gps)
                {
                    direct.receive_gnss(gnss, clock_us);
                }

                direct.receive_magnetic(magnetic, clock_us);
                direct.receive_barometer(barometer, clock_us);
                if (direct.fusion_ready())
                {
                    direct.begin_fusion();
                    auto const model = direct.model_request().required
                                           ? module.lookup_magnetic_model(direct.model_request())
                                           : std::optional<Session::magnetic_model_type::sample_type>{};
                    (void)direct.complete_fusion(model);
                    direct.update_bias_stability();
                    (void)direct.take_innovations();
                }
            }

            auto const & actual = module.m_session;
            expect(step >= 3750 || (!actual.fault() && !direct.fault()),
                   "source replacement continues until the independent gyro-clipping failure");

            auto const & a = actual.state();
            auto const & b = direct.state();
            auto const & ao = actual.output_predictor().current();
            auto const & bo = direct.output_predictor().current();
            equal = same_bits(a.p_n, b.p_n) && same_bits(a.v_n, b.v_n) && same_bits(a.b_a, b.b_a) &&
                    same_bits(a.b_g, b.b_g) && same_bits(a.q_nb.coefficients(), b.q_nb.coefficients()) &&
                    same_bits(actual.covariance(), direct.covariance()) && same_bits(ao.p_n, bo.p_n) &&
                    same_bits(ao.v_n, bo.v_n) && same_bits(ao.q_nb.coefficients(), bo.q_nb.coefficients()) &&
                    ao.time_us == bo.time_us && actual.fusion_time_us() == direct.fusion_time_us() &&
                    actual.initialized() == direct.initialized() && actual.fault() == direct.fault() &&
                    actual.statistics().predictions == direct.statistics().predictions &&
                    actual.statistics().arrival_rejections == direct.statistics().arrival_rejections &&
                    actual.statistics().errors == direct.statistics().errors &&
                    actual.gnss_state().corrections == direct.gnss_state().corrections &&
                    actual.magnetic_state().corrections == direct.magnetic_state().corrections &&
                    actual.resets().odometry_count == direct.resets().odometry_count;
            if (!equal)
            {
                std::fprintf(stderr, "Standalone/module mismatch at tick %u\n", step);
            }
        }

        expect(equal && direct.initialized() && direct.statistics().predictions > 500 && direct.fault(),
               "canonical standalone/module sequence preserves exact state/P, epochs, decisions, resets and fault");
    }

private:
    FormalEskf m_filter;
    std::array<orb_id_t, 7U> m_topics{ORB_ID(vehicle_attitude),        ORB_ID(vehicle_local_position),
                                      ORB_ID(vehicle_global_position), ORB_ID(vehicle_odometry),
                                      ORB_ID(estimator_status),        ORB_ID(estimator_status_flags),
                                      ORB_ID(estimator_sensor_bias)};
    std::array<int, 7U> m_outputs{};
    vehicle_imu_s m_sample{};
    bool m_armed = false;
    bool m_landed = true, m_at_rest = true;
    bool m_in_ground_effect = false, m_fixed_wing = false, m_send_status = true, m_send_land = true;
    float m_baro_altitude = 488.f;
    double m_gps_altitude = 488.;
    float m_gps_vertical_accuracy = 1.f;
    double m_latitude_deg = 47.397742, m_longitude_deg = 8.545594;
    bool m_send_gps = true, m_send_magnetic = true, m_send_barometer = true;
    float m_magnetic_east = 0.01f;
    bool m_gps_velocity_valid = true;
    std::uint32_t m_gps_device = 201U, m_mag_device = 301U, m_baro_device = 401U;
    std::uint8_t m_mag_calibration{};
    uORB::Publication<vehicle_imu_s> m_imu_pub{ORB_ID(vehicle_imu)};
    uORB::Publication<sensor_gps_s> m_gps_pub{ORB_ID(vehicle_gps_position)};
    uORB::Publication<vehicle_magnetometer_s> m_mag_pub{ORB_ID(vehicle_magnetometer)};
    uORB::Publication<vehicle_air_data_s> m_baro_pub{ORB_ID(vehicle_air_data)};
    uORB::Publication<vehicle_land_detected_s> m_land_pub{ORB_ID(vehicle_land_detected)};
    uORB::Publication<vehicle_status_s> m_status_pub{ORB_ID(vehicle_status)};
}; /* end class InsSessionTest */

namespace
{
enum class Allocation
{
    reference_250,
    common,
    all_profiles,
    direct,
    aggregate,
    barometer_off,
    magnetic,
    magnetic_model,
    magnetic_adoption,
    gravity,
    gravity_sampling,
    stationary,
    ground_effect,
    ground_effect_four,
    ground_effect_excluded
};

struct Case
{
    std::string_view id;
    void (*run)();
    bool record;
    bool default_run = true;
    Allocation allocation = Allocation::reference_250;
};

bool applicable(Case const & entry)
{
    namespace profile = formal_eskf::px4::profile;
    if (!profile::height::barometer_enabled && entry.allocation != Allocation::barometer_off &&
        entry.allocation != Allocation::ground_effect_excluded && entry.allocation != Allocation::all_profiles)
    {
        return false;
    }
    bool const magnetic_variant = !ESKF_CFG_WMM || ESKF_CFG_MAG_REQUIRE_WMM || ESKF_CFG_MAG_CHECK_INCLINATION ||
                                  !ESKF_MAG_TILT || ESKF_CFG_WMM_INTERVAL_MS != 10000;
    if (magnetic_variant && entry.allocation != Allocation::magnetic &&
        entry.allocation != Allocation::magnetic_model && entry.allocation != Allocation::magnetic_adoption &&
        entry.allocation != Allocation::all_profiles)
    {
        return false;
    }
    bool const gravity_variant = !ESKF_CFG_GRAVITY_AIDING || !ESKF_ZUPT;
    if (gravity_variant && entry.allocation != Allocation::gravity &&
        entry.allocation != Allocation::gravity_sampling && entry.allocation != Allocation::stationary &&
        entry.allocation != Allocation::all_profiles)
    {
        return false;
    }
    if (ESKF_CFG_GROUND_EFFECT && profile::height::barometer_enabled && entry.allocation != Allocation::ground_effect &&
        entry.allocation != Allocation::ground_effect_four && entry.allocation != Allocation::all_profiles)
    {
        return false;
    }
    switch (entry.allocation)
    {
    case Allocation::all_profiles:
    case Allocation::common:
        return true;
    case Allocation::reference_250:
        return !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    case Allocation::direct:
        return !ESKF_CFG_IMU_ACCUMULATION;
    case Allocation::aggregate:
        return ESKF_CFG_IMU_ACCUMULATION;
    case Allocation::magnetic_adoption:
        return ESKF_CFG_WMM && ESKF_CFG_WMM_INTERVAL_MS == 5000 && !ESKF_CFG_IMU_ACCUMULATION &&
               profile::input_period_us == 4000;
    case Allocation::magnetic_model:
        return ESKF_CFG_WMM && !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    case Allocation::magnetic:
        return !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    case Allocation::gravity:
        return !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    case Allocation::gravity_sampling:
        return ESKF_CFG_GRAVITY_AIDING && !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    case Allocation::stationary:
        return ESKF_ZUPT && !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    case Allocation::ground_effect:
        return ESKF_CFG_GROUND_EFFECT && profile::height::barometer_enabled && !ESKF_CFG_IMU_ACCUMULATION &&
               profile::input_period_us == 4000;
    case Allocation::ground_effect_four:
        return ESKF_CFG_GROUND_EFFECT && ESKF_CFG_GROUND_DEADZONE == 4. && profile::height::barometer_enabled &&
               !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    case Allocation::ground_effect_excluded:
        return (!ESKF_CFG_GROUND_EFFECT || !profile::height::barometer_enabled) && !ESKF_CFG_IMU_ACCUMULATION &&
               profile::input_period_us == 4000;
    case Allocation::barometer_off:
        return !profile::height::barometer_enabled && !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000;
    }
    return false;
}

bool valid_registry(std::span<Case const> cases)
{
    if (cases.empty())
    {
        return false;
    }
    for (std::size_t i = 0; i < cases.size(); ++i)
    {
        auto const & entry = cases[i];
        auto const previous = cases.first(i);
        if (entry.id.empty() || entry.run == nullptr ||
            std::any_of(previous.begin(), previous.end(), [&](Case const & other) { return entry.id == other.id; }))
        {
            return false;
        }
    }
    return true;
}

bool execute_case(Case const & entry)
{
    if (trace_path != nullptr && trace_file == nullptr)
    {
        trace_file = std::fopen(trace_path, "wb");
        if (trace_file == nullptr)
        {
            std::perror("open comparison trace");
            return false;
        }
    }

    std::cout.flush();
    std::cerr.flush();
    std::fflush(nullptr);
    int channel[2];
    if (pipe(channel) != 0)
    {
        std::perror("open case result pipe");
        return false;
    }
    pid_t const child = fork();
    if (child == 0)
    {
        close(channel[0]);
        alarm(60);
        formal_eskf::test::Context checks;
        active_test = &checks;
        if (!entry.record)
        {
            trace_file = nullptr;
        }

        uORB::Manager::initialize();
        param_init();
        std::int32_t const period = formal_eskf::px4::profile::history::parameters.filter_interval_us;
        expect(param_set_no_notification(param_find("FESKF_DT_US"), &period) == 0,
               "select the filter interval matching the compiled test profile");
        auto const setup_assertions = checks.assertions();
        entry.run();
        if (checks.assertions() == setup_assertions)
        {
            expect(false, "case performed no assertions");
        }
        if (trace_file != nullptr)
        {
            bool const written = std::ferror(trace_file) == 0;
            int const closed = std::fclose(trace_file);
            expect(written && closed == 0, "write complete comparison trace");
        }

        std::cout.flush();
        std::cerr.flush();
        std::fflush(nullptr);
        std::array<std::uint64_t, 2> const report{checks.assertions(), std::uint64_t(checks.failures())};
        ssize_t written;
        do
        {
            written = write(channel[1], report.data(), sizeof(report));
        } while (written < 0 && errno == EINTR);
        close(channel[1]);
        if (written != static_cast<ssize_t>(sizeof(report)))
        {
            _exit(2);
        }
        _exit(checks.failures() == 0 ? 0 : 1);
    }

    close(channel[1]);
    int status{};
    pid_t waited = -1;
    if (child > 0)
    {
        do
        {
            waited = waitpid(child, &status, 0);
        } while (waited < 0 && errno == EINTR);
    }
    std::array<std::uint64_t, 2> report{};
    ssize_t received;
    do
    {
        received = read(channel[0], report.data(), sizeof(report));
    } while (received < 0 && errno == EINTR);
    close(channel[0]);
    bool const passed = child > 0 && waited == child && WIFEXITED(status) && WEXITSTATUS(status) == 0 &&
                        received == static_cast<ssize_t>(sizeof(report)) && report[0] > 0 && report[1] == 0;
    if (!passed)
    {
        std::fprintf(stderr, "FAIL: isolated case %.*s (wait=%d status=%d)\n", int(entry.id.size()), entry.id.data(),
                     int(waited), status);
    }
    return passed;
}

bool check_runner()
{
    Case const good{"runner.pass", [] { expect(true, "positive control"); }, false};
    Case const duplicate[]{good, good};
    Case const no_id{"", good.run, false};
    Case const no_operation{"missing", nullptr, false};
    bool passed = valid_registry(std::span(&good, 1)) && !valid_registry({}) && !valid_registry(duplicate) &&
                  !valid_registry(std::span(&no_id, 1)) && !valid_registry(std::span(&no_operation, 1));
    passed = execute_case(good) && passed;
    Case const rejected[] = {
        {"runner.failure", [] { expect(false, "negative assertion control"); }, false},
        {"runner.empty", [] {}, false},
        {"runner.early_exit", [] { _exit(0); }, false},
        {"runner.signal", [] { raise(SIGTERM); }, false},
        {"runner.timeout",
         []
         {
             alarm(1);
             pause();
         },
         false},
    };
    for (auto const & entry : rejected)
    {
        passed = !execute_case(entry) && passed;
    }
    std::printf("Runner controls: %s\n", passed ? "PASS" : "FAIL");
    return passed;
}

std::vector<Case> registered_cases()
{
    using Test = InsSessionTest;
    std::vector<Case> cases;
    cases.push_back({"PX4.gnss_noise.mounting_reset", [] { formal_eskf::testing::gnss_noise(1.f, .6f, true); }, false});
    cases.push_back({"PX4.gnss_loss.outage",
                     [] { formal_eskf::testing::gnss_loss_recovery(formal_eskf::testing::GnssLoss::outage); }, false});
    cases.push_back({"PX4.gnss_loss.quality",
                     [] { formal_eskf::testing::gnss_loss_recovery(formal_eskf::testing::GnssLoss::quality); }, false});
    cases.push_back({"PX4.gnss_loss.innovation",
                     [] { formal_eskf::testing::gnss_loss_recovery(formal_eskf::testing::GnssLoss::innovation); },
                     false});
    cases.push_back({"PX4.gnss_quality.initial", formal_eskf::testing::gnss_quality_initial, false});
    cases.push_back({"PX4.gnss_noise.below_floor", [] { formal_eskf::testing::gnss_noise(0.f, 0.f); }, false});
    cases.push_back({"PX4.gnss_noise.floor", [] { formal_eskf::testing::gnss_noise(.5f, .3f); }, false});
    cases.push_back({"PX4.gnss_noise.above_floor", [] { formal_eskf::testing::gnss_noise(1.f, .6f); }, false});
    cases.push_back({"PX4.gnss_noise.cap", [] { formal_eskf::testing::gnss_noise(10.f, .4f); }, false});
    cases.push_back({"PX4.gnss_noise.above_cap", [] { formal_eskf::testing::gnss_noise(15.f, .4f); }, false});
    cases.push_back({"PX4.gnss_groups.late_failure", formal_eskf::testing::gnss_late_failure, false});
    cases.push_back({"PX4.gnss_quality.source_recovery", formal_eskf::testing::gnss_source_recovery, false});
    cases.push_back(
        {"PX4.gnss_groups.position_rejected", [] { formal_eskf::testing::gnss_group_rejection(true); }, false});
    cases.push_back(
        {"PX4.gnss_groups.velocity_rejected", [] { formal_eskf::testing::gnss_group_rejection(false); }, false});
    cases.push_back({"PX4.gnss_mandatory.fix",
                     [] { formal_eskf::testing::gnss_mandatory(formal_eskf::testing::GnssInvalid::fix); }, false});
    cases.push_back(
        {"PX4.gnss_mandatory.velocity_unavailable",
         [] { formal_eskf::testing::gnss_mandatory(formal_eskf::testing::GnssInvalid::velocity_unavailable); }, false});
    cases.push_back({"PX4.gnss_mandatory.latitude",
                     [] { formal_eskf::testing::gnss_mandatory(formal_eskf::testing::GnssInvalid::latitude); }, false});
    cases.push_back({"PX4.gnss_mandatory.dop",
                     [] { formal_eskf::testing::gnss_mandatory(formal_eskf::testing::GnssInvalid::dop); }, false});
    cases.push_back(
        {"PX4.gnss_mandatory.nonfinite_accuracy",
         [] { formal_eskf::testing::gnss_mandatory(formal_eskf::testing::GnssInvalid::nonfinite_accuracy); }, false});
    cases.push_back({"PX4.gnss_mandatory.negative_accuracy",
                     [] { formal_eskf::testing::gnss_mandatory(formal_eskf::testing::GnssInvalid::negative_accuracy); },
                     false});
    cases.push_back(
        {"PX4.gnss_mandatory.nonfinite_velocity",
         [] { formal_eskf::testing::gnss_mandatory(formal_eskf::testing::GnssInvalid::nonfinite_velocity); }, false});
    cases.push_back({"PX4.gnss_quality.recovery", formal_eskf::testing::gnss_quality_recovery, false});
    cases.push_back(
        {"PX4.gnss_quality.satellites.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::satellites, true); }, false});
    cases.push_back(
        {"PX4.gnss_quality.satellites.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::satellites, false); }, false});
    cases.push_back({"PX4.gnss_quality.pdop.enabled",
                     [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::pdop, true); },
                     false});
    cases.push_back({"PX4.gnss_quality.pdop.disabled",
                     [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::pdop, false); },
                     false});
    cases.push_back(
        {"PX4.gnss_quality.horizontal_accuracy.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::horizontal_accuracy, true); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.horizontal_accuracy.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::horizontal_accuracy, false); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.vertical_accuracy.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::vertical_accuracy, true); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.vertical_accuracy.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::vertical_accuracy, false); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.speed_accuracy.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::speed_accuracy, true); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.speed_accuracy.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::speed_accuracy, false); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.horizontal_drift.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::horizontal_drift, true); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.horizontal_drift.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::horizontal_drift, false); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.vertical_drift.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::vertical_drift, true); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.vertical_drift.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::vertical_drift, false); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.horizontal_speed.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::horizontal_speed, true); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.horizontal_speed.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::horizontal_speed, false); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.vertical_speed.enabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::vertical_speed, true); },
         false});
    cases.push_back(
        {"PX4.gnss_quality.vertical_speed.disabled",
         [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::vertical_speed, false); },
         false});
    cases.push_back({"PX4.gnss_quality.spoofed.enabled",
                     [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::spoofed, true); },
                     false});
    cases.push_back({"PX4.gnss_quality.spoofed.disabled",
                     [] { formal_eskf::testing::gnss_quality_check(formal_eskf::testing::GnssCheck::spoofed, false); },
                     false});
    cases.push_back(
        {"PX4.profile_source", formal_eskf::testing::profile_source, false, true, Allocation::all_profiles});
    cases.push_back({"PX4.profile_output", Test::profile_output, false, true, Allocation::common});
    cases.push_back(
        {"PX4.profile_partial.reset", [] { Test::profile_partial_group(false); }, false, true, Allocation::aggregate});
    cases.push_back(
        {"PX4.profile_partial.rebase", [] { Test::profile_partial_group(true); }, false, true, Allocation::aggregate});
    cases.push_back({"PX4.profile_aggregate_motion", formal_eskf::testing::profile_aggregate_motion, false, true,
                     Allocation::aggregate});
    using ProfileTiming = formal_eskf::testing::ProfileTiming;
    cases.push_back({"PX4.profile_timing.nominal", [] { formal_eskf::testing::profile_timing(ProfileTiming::nominal); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.profile_timing.minimum", [] { formal_eskf::testing::profile_timing(ProfileTiming::minimum); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.profile_timing.maximum", [] { formal_eskf::testing::profile_timing(ProfileTiming::maximum); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.profile_timing.jitter", [] { formal_eskf::testing::profile_timing(ProfileTiming::jitter); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.profile_fault.ingress", [] { formal_eskf::testing::profile_fault(false); }, false, true,
                     Allocation::all_profiles});
    cases.push_back({"PX4.profile_fault.feedback", [] { formal_eskf::testing::profile_fault(true); }, false, true,
                     Allocation::all_profiles});
    cases.push_back(
        {"PX4.imu_reset.accelerometer", [] { formal_eskf::testing::imu_reset_commit(true, false); }, false});
    cases.push_back({"PX4.imu_reset.gyroscope", [] { formal_eskf::testing::imu_reset_commit(false, true); }, false});
    cases.push_back({"PX4.imu_reset.both", [] { formal_eskf::testing::imu_reset_commit(true, true); }, false});
    using ImuFailure = formal_eskf::testing::ImuFailure;
    cases.push_back({"PX4.imu_change.duplicate",
                     [] { formal_eskf::testing::imu_change_failure(ImuFailure::duplicate); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.imu_change.nonfinite",
                     [] { formal_eskf::testing::imu_change_failure(ImuFailure::nonfinite); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.imu_change.gyro_clipped",
                     [] { formal_eskf::testing::imu_change_failure(ImuFailure::gyro_clipped); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.imu_change.unknown_clipping",
                     [] { formal_eskf::testing::imu_change_failure(ImuFailure::unknown_clipping); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.imu_change.oversized_gap",
                     [] { formal_eskf::testing::imu_change_failure(ImuFailure::oversized_gap); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.imu_change.reset_variance",
                     [] { formal_eskf::testing::imu_change_failure(ImuFailure::reset_variance); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.imu_health_order", Test::imu_health_order, false});
    cases.push_back({"PX4.imu_source_history", formal_eskf::testing::imu_source_history, false});
    cases.push_back({"PX4.imu_clipping_health", formal_eskf::testing::imu_clipping_health, false});
    cases.push_back({"PX4.imu_noise.none", [] { formal_eskf::testing::imu_noise_prediction(0, false); }, false});
    cases.push_back({"PX4.imu_noise.x", [] { formal_eskf::testing::imu_noise_prediction(1, false); }, false});
    cases.push_back({"PX4.imu_noise.y", [] { formal_eskf::testing::imu_noise_prediction(2, false); }, false});
    cases.push_back({"PX4.imu_noise.xy", [] { formal_eskf::testing::imu_noise_prediction(3, false); }, false});
    cases.push_back({"PX4.imu_noise.z", [] { formal_eskf::testing::imu_noise_prediction(4, false); }, false});
    cases.push_back({"PX4.imu_noise.xz", [] { formal_eskf::testing::imu_noise_prediction(5, false); }, false});
    cases.push_back({"PX4.imu_noise.yz", [] { formal_eskf::testing::imu_noise_prediction(6, false); }, false});
    cases.push_back({"PX4.imu_noise.xyz", [] { formal_eskf::testing::imu_noise_prediction(7, false); }, false});
    cases.push_back({"PX4.imu_noise.prior_fault", [] { formal_eskf::testing::imu_noise_prediction(0, true); }, false});
    cases.push_back({"PX4.imu_noise_recovery", formal_eskf::testing::imu_noise_recovery, false});
    cases.push_back({"PX4.imu_peaks_and_holds", formal_eskf::testing::imu_peaks_and_holds, false});
    cases.push_back({"PX4.staged_seed.nonfinite", [] { Test::staged_seed(Test::SeedInput::nonfinite); }, false, true,
                     Allocation::all_profiles});
    cases.push_back({"PX4.staged_seed.clipped", [] { Test::staged_seed(Test::SeedInput::clipped); }, false, true,
                     Allocation::all_profiles});
    cases.push_back({"PX4.staged_seed.rotating", [] { Test::staged_seed(Test::SeedInput::rotating); }, false, true,
                     Allocation::all_profiles});
    cases.push_back({"PX4.staged_seed.free_fall", [] { Test::staged_seed(Test::SeedInput::free_fall); }, false, true,
                     Allocation::all_profiles});
    cases.push_back(
        {"PX4.staged_order.heading_first", [] { Test::staged_order(false, false); }, false, true, Allocation::common});
    cases.push_back(
        {"PX4.staged_order.barometer_first", [] { Test::staged_order(true, false); }, false, true, Allocation::common});
    cases.push_back(
        {"PX4.staged_order.velocity_only", [] { Test::staged_order(false, true); }, false, true, Allocation::common});
    cases.push_back({"PX4.staged_outage.gnss", [] { Test::staged_source_outage(Test::MissingSource::gnss); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.staged_outage.magnetic", [] { Test::staged_source_outage(Test::MissingSource::magnetic); },
                     false, true, Allocation::common});
    cases.push_back({"PX4.staged_outage.barometer", [] { Test::staged_source_outage(Test::MissingSource::barometer); },
                     false, true, Allocation::common});
    cases.push_back({"PX4.staged_outage.gnss_and_magnetic",
                     [] { Test::staged_source_outage(Test::MissingSource::gnss_and_magnetic); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.timing_history", formal_eskf::testing::timing_history, false});
    cases.push_back({"PX4.timing_offsets", formal_eskf::testing::timing_offsets, false});
    cases.push_back({"PX4.timing_gnss_schedule", formal_eskf::testing::timing_gnss_schedule, false});
    cases.push_back({"PX4.timing_burst", [] { formal_eskf::testing::timing_burst(false); }, false});
    cases.push_back({"PX4.timing_overflow", [] { formal_eskf::testing::timing_burst(true); }, false});
    cases.push_back({"PX4.timing_transport", formal_eskf::testing::timing_transport, false});
    cases.push_back({"PX4.timing_age.below", [] { formal_eskf::testing::timing_retained_age(99999); }, false});
    cases.push_back({"PX4.timing_age.equal", [] { formal_eskf::testing::timing_retained_age(100000); }, false});
    cases.push_back({"PX4.timing_age.above", [] { formal_eskf::testing::timing_retained_age(100001); }, false});
    cases.push_back({"PX4.timing_expiry",
                     [] { formal_eskf::testing::timing_fault(formal_eskf::testing::TimingFault::output_expiry); },
                     false});
    cases.push_back({"PX4.timing_gap_fault",
                     [] { formal_eskf::testing::timing_fault(formal_eskf::testing::TimingFault::oversized_gap); },
                     false});
    cases.push_back({"PX4.timing_history_fault",
                     [] { formal_eskf::testing::timing_fault(formal_eskf::testing::TimingFault::history_epoch); },
                     false});
    cases.push_back({"PX4.input_imu", formal_eskf::testing::input_imu, false});
    cases.push_back({"PX4.input_gnss", formal_eskf::testing::input_gnss, false});
    cases.push_back({"PX4.input_magnetic", formal_eskf::testing::input_magnetic, false});
    cases.push_back({"PX4.input_air_data", formal_eskf::testing::input_air_data, false});
    cases.push_back({"PX4.input_context", formal_eskf::testing::input_context, false});
    cases.push_back(
        {"PX4.lifecycle_commands", formal_eskf::testing::lifecycle_commands, false, true, Allocation::common});
    cases.push_back(
        {"PX4.lifecycle_resources", formal_eskf::testing::lifecycle_resources, false, true, Allocation::all_profiles});
    cases.push_back({"PX4.lifecycle_publication.vehicle_attitude",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_attitude), false); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.lifecycle_publication.vehicle_local_position",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_local_position), false); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.lifecycle_publication.vehicle_global_position",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_global_position), false); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.lifecycle_publication.vehicle_odometry",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_odometry), false); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.lifecycle_publication.estimator_status",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(estimator_status), false); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.lifecycle_publication.estimator_status_flags",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(estimator_status_flags), false); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.lifecycle_publication.estimator_sensor_bias",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(estimator_sensor_bias), false); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.lifecycle_first_write.vehicle_attitude",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_attitude), true); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.lifecycle_first_write.vehicle_local_position",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_local_position), true); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.lifecycle_first_write.vehicle_global_position",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_global_position), true); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.lifecycle_first_write.vehicle_odometry",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(vehicle_odometry), true); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.lifecycle_first_write.estimator_status",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(estimator_status), true); }, false, true,
                     Allocation::common});
    cases.push_back({"PX4.lifecycle_first_write.estimator_status_flags",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(estimator_status_flags), true); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.lifecycle_first_write.estimator_sensor_bias",
                     [] { formal_eskf::testing::lifecycle_publication(ORB_ID(estimator_sensor_bias), true); }, false,
                     true, Allocation::common});
    cases.push_back({"PX4.configuration_boundaries", formal_eskf::testing::configuration_boundaries, false});
    cases.push_back({"PX4.configuration_precedence", formal_eskf::testing::configuration_precedence, false});
    cases.push_back({"PX4.configuration_restart", formal_eskf::testing::configuration_restart, false});
    cases.push_back({"PX4.gnss_controls", Test::gnss_controls, true});
    cases.push_back({"PX4.staged_consumers", Test::staged_consumers, true, true, Allocation::common});
    cases.push_back(
        {"PX4.consumer_accuracy.position", [] { Test::consumer_accuracy(false); }, false, true, Allocation::common});
    cases.push_back(
        {"PX4.consumer_accuracy.velocity", [] { Test::consumer_accuracy(true); }, false, true, Allocation::common});
    cases.push_back(
        {"PX4.consumer_heading.older", [] { Test::consumer_external_heading(-1); }, false, true, Allocation::common});
    cases.push_back(
        {"PX4.consumer_heading.equal", [] { Test::consumer_external_heading(0); }, false, true, Allocation::common});
    cases.push_back(
        {"PX4.consumer_heading.newer", [] { Test::consumer_external_heading(1); }, false, true, Allocation::common});
    cases.push_back({"PX4.consumer_manual_heading", formal_eskf::testing::consumer_manual_heading, false, true,
                     Allocation::common});
    cases.push_back({"PX4.consumer_reset_matrix", Test::consumer_reset_matrix, false, true, Allocation::common});
    cases.push_back({"PX4.consumer_recovery", Test::consumer_recovery, false, true, Allocation::common});
    cases.push_back({"PX4.consumer_fault_restart", Test::consumer_fault_restart, false, true, Allocation::common});
    cases.push_back({"PX4.staged_attachment_failure", Test::staged_attachment_failure, true, true, Allocation::common});
    cases.push_back({"PX4.staged_stack_budget", Test::staged_stack_budget, true});
    cases.push_back({"PX4.polar_heading_unavailable", Test::polar_heading_unavailable, true});
    cases.push_back({"PX4.timing_parameters", Test::timing_parameters, true});
    cases.push_back({"PX4.delayed_pipeline", Test::delayed_pipeline, true});
    cases.push_back({"PX4.delayed_resets_and_failure", Test::delayed_resets_and_failure, true});
    cases.push_back({"PX4.delayed_source_changes", Test::delayed_source_changes, true});
    cases.push_back({"PX4.delayed_heading_reset", Test::delayed_heading_reset, true});
    cases.push_back({"PX4.alignment_interval_admission", Test::alignment_interval_admission, true});
    cases.push_back({"PX4.startup_parameters", Test::startup_parameters, true});
    cases.push_back({"PX4.startup", Test::startup, true});
    cases.push_back({"PX4.barometric_input", Test::barometric_input, true});
    cases.push_back({"PX4.barometric_reference_change.gnss", [] { Test::barometric_reference_change(true); }, true});
    cases.push_back(
        {"PX4.barometric_reference_change.barometer", [] { Test::barometric_reference_change(false); }, true});
    cases.push_back({"PX4.barometric_gnss_recovery", Test::barometric_gnss_recovery, true});
    cases.push_back({"PX4.barometric_receipt", Test::barometric_receipt, true});
    cases.push_back({"PX4.admission", Test::admission, true});
    cases.push_back({"PX4.gaps_and_periods", Test::gaps_and_periods, true});
    cases.push_back({"PX4.interval_boundaries", Test::interval_boundaries, true});
    cases.push_back({"PX4.gravity_conditions.eligible",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::eligible); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.disabled",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::disabled); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.aided",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::aided); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.high_force",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::high_force); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.rest_override",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::rest_override); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.stale_rest",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::stale_rest); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.clipped",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::clipped); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.unaligned",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::unaligned); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_conditions.unseeded",
                     [] { Test::gravity_conditions(InsSessionTest::GravityCase::unseeded); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_history", Test::gravity_history, true, true, Allocation::gravity_sampling});
    cases.push_back(
        {"PX4.gravity_periods_and_bias", Test::gravity_periods_and_bias, true, true, Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_failure.tilt", [] { Test::gravity_failure(InsSessionTest::GravityFailure::tilt); },
                     true, true, Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_failure.sample",
                     [] { Test::gravity_failure(InsSessionTest::GravityFailure::sample); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.gravity_failure.correction",
                     [] { Test::gravity_failure(InsSessionTest::GravityFailure::correction); }, true, true,
                     Allocation::gravity_sampling});
    cases.push_back(
        {"PX4.gravity_in_run.enabled", [] { Test::gravity_in_run(true); }, true, true, Allocation::gravity_sampling});
    cases.push_back(
        {"PX4.gravity_in_run.disabled", [] { Test::gravity_in_run(false); }, true, true, Allocation::gravity_sampling});
    cases.push_back({"PX4.magnetic_outage.unaided", [] { Test::magnetic_outage(false); }, true});
    cases.push_back({"PX4.magnetic_outage.aided", [] { Test::magnetic_outage(true); }, true});
    cases.push_back(
        {"PX4.magnetic_input.stale", [] { Test::magnetic_input(InsSessionTest::MagneticInputCase::stale); }, true});
    cases.push_back(
        {"PX4.magnetic_input.future", [] { Test::magnetic_input(InsSessionTest::MagneticInputCase::future); }, true});
    cases.push_back({"PX4.magnetic_input.duplicate",
                     [] { Test::magnetic_input(InsSessionTest::MagneticInputCase::duplicate); }, true});
    cases.push_back({"PX4.magnetic_input.non_finite",
                     [] { Test::magnetic_input(InsSessionTest::MagneticInputCase::non_finite); }, true});
    cases.push_back({"PX4.magnetic_input.zero_field",
                     [] { Test::magnetic_input(InsSessionTest::MagneticInputCase::zero_field); }, true});
    cases.push_back({"PX4.magnetic_input.invalid_device",
                     [] { Test::magnetic_input(InsSessionTest::MagneticInputCase::invalid_device); }, true});
    cases.push_back({"PX4.magnetic_source.ground",
                     [] { Test::magnetic_source(InsSessionTest::MagneticSourceCase::ground); }, true});
    cases.push_back({"PX4.magnetic_source.aided_air",
                     [] { Test::magnetic_source(InsSessionTest::MagneticSourceCase::aided_air); }, true});
    cases.push_back({"PX4.magnetic_source.unaided_air",
                     [] { Test::magnetic_source(InsSessionTest::MagneticSourceCase::unaided_air); }, true});
    cases.push_back({"PX4.magnetic_source.unknown",
                     [] { Test::magnetic_source(InsSessionTest::MagneticSourceCase::unknown); }, true});
    cases.push_back({"PX4.magnetic_source.stale_land",
                     [] { Test::magnetic_source(InsSessionTest::MagneticSourceCase::stale_land); }, true});
    cases.push_back({"PX4.magnetic_source.land_overrides_arming",
                     [] { Test::magnetic_source(InsSessionTest::MagneticSourceCase::land_overrides_arming); }, true});
    cases.push_back({"PX4.magnetic_bias_and_field", Test::magnetic_bias_and_field, true});
    cases.push_back({"PX4.magnetic_timeout.no_data", [] { Test::magnetic_timeout(false); }, true});
    cases.push_back({"PX4.magnetic_timeout.disturbance", [] { Test::magnetic_timeout(true); }, true});
    cases.push_back({"PX4.magnetic_failure.correction", [] { Test::magnetic_failure(false); }, true});
    cases.push_back({"PX4.magnetic_failure.reset", [] { Test::magnetic_failure(true); }, true});
    cases.push_back({"PX4.magnetic_heading_history", Test::magnetic_heading_history, true});
    cases.push_back({"PX4.magnetic_model_lookup", Test::magnetic_model_lookup, true});
    cases.push_back(
        {"PX4.magnetic_reference_change.health_only", [] { Test::magnetic_reference_change(false); }, true});
    cases.push_back({"PX4.magnetic_reference_change.geographic", [] { Test::magnetic_reference_change(true); }, true});
    cases.push_back({"PX4.navigation_fusion.normal", [] { Test::navigation_fusion(false); }, true});
    cases.push_back({"PX4.navigation_fusion.inhibited_bias", [] { Test::navigation_fusion(true); }, true});
    cases.push_back({"PX4.navigation_admission.duplicate",
                     [] { Test::navigation_admission(InsSessionTest::GnssInputCase::duplicate); }, true});
    cases.push_back({"PX4.navigation_admission.future",
                     [] { Test::navigation_admission(InsSessionTest::GnssInputCase::future); }, true});
    cases.push_back({"PX4.navigation_admission.stale",
                     [] { Test::navigation_admission(InsSessionTest::GnssInputCase::stale); }, true});
    cases.push_back({"PX4.navigation_admission.velocity_invalid",
                     [] { Test::navigation_admission(InsSessionTest::GnssInputCase::velocity_invalid); }, true});
    cases.push_back({"PX4.navigation_admission.metadata_invalid",
                     [] { Test::navigation_admission(InsSessionTest::GnssInputCase::metadata_invalid); }, true});
    cases.push_back({"PX4.navigation_admission.receiver",
                     [] { Test::navigation_admission(InsSessionTest::GnssInputCase::receiver); }, true});
    cases.push_back({"PX4.navigation_admission.quality",
                     [] { Test::navigation_admission(InsSessionTest::GnssInputCase::quality); }, true});
    cases.push_back({"PX4.navigation_outage", Test::navigation_outage, true});
    cases.push_back({"PX4.navigation_failure.correction", [] { Test::navigation_failure(false); }, true});
    cases.push_back({"PX4.navigation_failure.reset", [] { Test::navigation_failure(true); }, true});
    cases.push_back({"PX4.height_admission.duplicate",
                     [] { Test::height_admission(InsSessionTest::HeightInputCase::duplicate); }, true});
    cases.push_back(
        {"PX4.height_admission.future", [] { Test::height_admission(InsSessionTest::HeightInputCase::future); }, true});
    cases.push_back(
        {"PX4.height_admission.stale", [] { Test::height_admission(InsSessionTest::HeightInputCase::stale); }, true});
    cases.push_back({"PX4.height_admission.invalid",
                     [] { Test::height_admission(InsSessionTest::HeightInputCase::invalid); }, true});
    cases.push_back({"PX4.height_admission.calibration",
                     [] { Test::height_admission(InsSessionTest::HeightInputCase::calibration); }, true});
    cases.push_back({"PX4.height_admission.unqualified",
                     [] { Test::height_admission(InsSessionTest::HeightInputCase::unqualified); }, true});
    cases.push_back({"PX4.height_transaction_failure", Test::height_transaction_failure, true});
    cases.push_back({"PX4.height_output_failure", Test::height_output_failure, true});
    cases.push_back({"PX4.navigation_rejected_quality", Test::navigation_rejected_quality, true});
    cases.push_back({"PX4.navigation_timeout", Test::navigation_timeout, true});
    cases.push_back({"PX4.height_combined_resets", Test::height_combined_resets, true});
    cases.push_back({"PX4.ground_effect_producer.with_gnss", [] { Test::ground_effect_producer(true); }, true, true,
                     Allocation::ground_effect_four});
    cases.push_back({"PX4.ground_effect_producer.without_gnss", [] { Test::ground_effect_producer(false); }, true, true,
                     Allocation::ground_effect_four});
    cases.push_back({"PX4.ground_effect_binding.land_air",
                     [] { Test::ground_effect_binding(Test::GroundBinding::land_air); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.land_ground",
                     [] { Test::ground_effect_binding(Test::GroundBinding::land_ground); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.status_fresh",
                     [] { Test::ground_effect_binding(Test::GroundBinding::status_fresh); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.status_equal",
                     [] { Test::ground_effect_binding(Test::GroundBinding::status_equal); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.status_stale",
                     [] { Test::ground_effect_binding(Test::GroundBinding::status_stale); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.status_absent",
                     [] { Test::ground_effect_binding(Test::GroundBinding::status_absent); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.status_future",
                     [] { Test::ground_effect_binding(Test::GroundBinding::status_future); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.land_future",
                     [] { Test::ground_effect_binding(Test::GroundBinding::land_future); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.land_fresh",
                     [] { Test::ground_effect_binding(Test::GroundBinding::land_fresh); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.land_equal",
                     [] { Test::ground_effect_binding(Test::GroundBinding::land_equal); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.land_stale",
                     [] { Test::ground_effect_binding(Test::GroundBinding::land_stale); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.land_absent",
                     [] { Test::ground_effect_binding(Test::GroundBinding::land_absent); }, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_binding.both_absent",
                     [] { Test::ground_effect_binding(Test::GroundBinding::both_absent); }, true, true,
                     Allocation::ground_effect});

    cases.push_back({"PX4.ground_effect_status_renewal", Test::ground_effect_status_renewal, true, true,
                     Allocation::ground_effect});
    cases.push_back(
        {"PX4.ground_effect_in_run", Test::ground_effect_in_run, true, true, Allocation::ground_effect_four});
    cases.push_back({"PX4.ground_effect_missing_context", Test::ground_effect_missing_context, true, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_timing", Test::timing_parameters, false, true, Allocation::ground_effect});
    cases.push_back({"PX4.module_memory", Test::module_memory, false, true, Allocation::all_profiles});
    cases.push_back(
        {"PX4.ground_effect_admission", Test::ground_effect_admission, false, true, Allocation::ground_effect});
    cases.push_back(
        {"PX4.ground_effect_quiet_restart", Test::ground_effect_quiet_restart, false, true, Allocation::ground_effect});
    cases.push_back(
        {"PX4.ground_effect_configuration", Test::configured_profile, false, true, Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_disabled", formal_eskf::testing::ground_effect_excluded, false, true,
                     Allocation::ground_effect_excluded});
    cases.push_back({"PX4.ground_effect_residual.positive",
                     [] { formal_eskf::testing::ground_effect_residual(false, false); }, false, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_residual.negative",
                     [] { formal_eskf::testing::ground_effect_residual(true, false); }, false, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_residual.rejected",
                     [] { formal_eskf::testing::ground_effect_residual(false, true); }, false, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_limited", formal_eskf::testing::ground_effect_limited, false, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_reference", formal_eskf::testing::ground_effect_reference, false, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_source.device", [] { formal_eskf::testing::height_source_change(false, true); },
                     false, true, Allocation::ground_effect});
    cases.push_back({"PX4.ground_effect_source.calibration",
                     [] { formal_eskf::testing::height_source_change(true, true); }, false, true,
                     Allocation::ground_effect});
    cases.push_back({"PX4.navigation_context.fresh_land", [] { Test::navigation_context(true, true); }, true});
    cases.push_back({"PX4.navigation_context.arming_fallback", [] { Test::navigation_context(false, true); }, true});
    cases.push_back({"PX4.navigation_context.no_context", [] { Test::navigation_context(false, false); }, true});
    cases.push_back(
        {"PX4.output_delivery.vehicle_attitude", [] { Test::output_delivery(ORB_ID(vehicle_attitude)); }, false});
    cases.push_back({"PX4.output_delivery.vehicle_local_position",
                     [] { Test::output_delivery(ORB_ID(vehicle_local_position)); }, false});
    cases.push_back({"PX4.output_delivery.vehicle_global_position",
                     [] { Test::output_delivery(ORB_ID(vehicle_global_position)); }, false});
    cases.push_back(
        {"PX4.output_delivery.vehicle_odometry", [] { Test::output_delivery(ORB_ID(vehicle_odometry)); }, false});
    cases.push_back(
        {"PX4.output_delivery.estimator_status", [] { Test::output_delivery(ORB_ID(estimator_status)); }, false});
    cases.push_back({"PX4.output_delivery.estimator_status_flags",
                     [] { Test::output_delivery(ORB_ID(estimator_status_flags)); }, false});
    cases.push_back({"PX4.output_delivery.estimator_sensor_bias",
                     [] { Test::output_delivery(ORB_ID(estimator_sensor_bias)); }, false});
    cases.push_back({"PX4.output_no_subscribers", Test::output_no_subscribers, false});
    cases.push_back({"PX4.output_restart_messages", Test::output_restart_messages, false});
    cases.push_back({"PX4.output_missing_datum", Test::output_missing_datum, false});
    cases.push_back({"PX4.output_speed_domain", Test::output_speed_domain, false});
    cases.push_back({"PX4.output_vertical_mapping", Test::output_vertical_mapping, false});
    cases.push_back({"PX4.output_covariance_blocks", Test::output_covariance_blocks, false});
    cases.push_back({"PX4.output_read_only", Test::output_read_only, false});
    cases.push_back({"PX4.output_mapping.valid", [] { Test::output_mapping(false, false); }, true});
    cases.push_back({"PX4.output_mapping.stale", [] { Test::output_mapping(true, false); }, true});
    cases.push_back({"PX4.output_mapping.fault", [] { Test::output_mapping(false, true); }, true});
    cases.push_back({"PX4.output_cadence", Test::output_cadence, true});
    cases.push_back({"PX4.fault.non_finite", [] { Test::fault(InsSessionTest::Fault::non_finite); }, true});
    cases.push_back({"PX4.fault.overlap", [] { Test::fault(InsSessionTest::Fault::overlap); }, true});
    cases.push_back({"PX4.fault.outage", [] { Test::fault(InsSessionTest::Fault::outage); }, true});
    cases.push_back({"PX4.fault.prediction", [] { Test::fault(InsSessionTest::Fault::prediction); }, true});
    cases.push_back({"PX4.fault.quality", [] { Test::fault(InsSessionTest::Fault::quality); }, true});
    cases.push_back({"PX4.input_decoding", Test::input_decoding, false, true, Allocation::all_profiles});
    cases.push_back({"PX4.imu_source_continuation", Test::imu_source_continuation, false});
    cases.push_back({"PX4.publication_preparation", Test::publication_preparation, false, true, Allocation::common});
    cases.push_back({"PX4.resource_failures", Test::resource_failures, false});
    cases.push_back({"PX4.failure_input.seed.nonfinite",
                     [] { formal_eskf::testing::failure_input(formal_eskf::testing::FailureInput::nonfinite, false); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.failure_input.seed.period",
                     [] { formal_eskf::testing::failure_input(formal_eskf::testing::FailureInput::period, false); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.failure_input.seed.duplicate",
                     [] { formal_eskf::testing::failure_input(formal_eskf::testing::FailureInput::duplicate, false); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.failure_input.mature.nonfinite",
                     [] { formal_eskf::testing::failure_input(formal_eskf::testing::FailureInput::nonfinite, true); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.failure_input.mature.period",
                     [] { formal_eskf::testing::failure_input(formal_eskf::testing::FailureInput::period, true); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.failure_input.mature.duplicate",
                     [] { formal_eskf::testing::failure_input(formal_eskf::testing::FailureInput::duplicate, true); },
                     false, true, Allocation::all_profiles});
    cases.push_back({"PX4.service_failure_composition", formal_eskf::testing::service_failure_composition, false, true,
                     Allocation::magnetic});
    cases.push_back({"PX4.diagnostic_noninterference", formal_eskf::testing::diagnostic_noninterference, false});
    cases.push_back({"PX4.diagnostic_logger_loss", formal_eskf::testing::diagnostic_logger_loss, false});
    cases.push_back({"PX4.diagnostic_contention", Test::diagnostic_contention, false});
    cases.push_back({"PX4.diagnostic_concurrency", Test::diagnostic_concurrency, false});
    cases.push_back({"PX4.diagnostic_shutdown", Test::diagnostic_shutdown, false});
    cases.push_back({"PX4.sensor_position_parameters", Test::sensor_position_parameters, false});
    cases.push_back({"PX4.rotating_sensor_geometry", Test::rotating_sensor_geometry, false});
    cases.push_back({"PX4.body_reference_output", Test::body_reference_output, false});
    cases.push_back({"PX4.confidence_capabilities.all_aiding",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::all_aiding); }, false});
    cases.push_back({"PX4.confidence_capabilities.height_only",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::height_only); }, false});
    cases.push_back({"PX4.confidence_capabilities.horizontal_only",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::horizontal_only); }, false});
    cases.push_back({"PX4.confidence_capabilities.velocity_without_height",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::velocity_without_height); },
                     false});
    cases.push_back({"PX4.confidence_capabilities.source_changed",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::source_changed); }, false});
    cases.push_back({"PX4.confidence_capabilities.no_aiding",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::no_aiding); }, false});
    cases.push_back({"PX4.confidence_capabilities.no_tilt",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::no_tilt); }, false});
    cases.push_back({"PX4.confidence_capabilities.stale",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::stale); }, false});
    cases.push_back({"PX4.confidence_capabilities.fault",
                     [] { Test::confidence_capabilities(InsSessionTest::CapabilityCase::fault); }, false});
    cases.push_back({"PX4.bias_calibration_roundtrip", [] { Test::bias_calibration_roundtrip(false); }, false});
    cases.push_back({"PX4.bias_monitor_transitions", [] { Test::bias_calibration_roundtrip(true); }, false});
    cases.push_back({"PX4.bias_confidence", Test::bias_confidence, false});
    cases.push_back({"PX4.diagnostic_reset_events", Test::diagnostic_reset_events, false});
    cases.push_back({"PX4.diagnostic_events", Test::diagnostic_events, false});
    cases.push_back({"PX4.innovation_reporting", Test::innovation_reporting, false});
    cases.push_back({"PX4.heading_readiness.device", [] { Test::heading_readiness(false); }, false});
    cases.push_back({"PX4.heading_readiness.calibration", [] { Test::heading_readiness(true); }, false});
    cases.push_back({"PX4.diagnostic_mask_transitions", Test::diagnostic_mask_transitions, false});
    cases.push_back({"PX4.diagnostic_flags", Test::diagnostic_flags, false});
    cases.push_back({"PX4.navigation_covariance_frame", Test::navigation_covariance_frame, false});
    cases.push_back({"PX4.dateline_output", Test::dateline_output, false});
    cases.push_back({"PX4.origin_consumer_continuity", Test::origin_consumer_continuity, false});
    cases.push_back({"PX4.origin_recovery_failure", Test::origin_recovery_failure, false});
    cases.push_back({"PX4.origin_transaction", Test::origin_transaction, false});
    cases.push_back({"PX4.origin_admission", Test::origin_admission, false});
    cases.push_back({"PX4.automatic_origin.distance", [] { Test::automatic_origin(false); }, false});
    cases.push_back({"PX4.automatic_origin.high_latitude", [] { Test::automatic_origin(true); }, false});
    cases.push_back({"PX4.origin_retry", Test::origin_retry, false});
    cases.push_back({"PX4.origin_unavailable", Test::origin_unavailable, false});
    cases.push_back({"PX4.origin_current_span", Test::origin_current_span, false});
    cases.push_back(
        {"PX4.origin_failure.state", [] { Test::origin_failure(InsSessionTest::OriginFailure::state); }, false});
    cases.push_back(
        {"PX4.origin_failure.history", [] { Test::origin_failure(InsSessionTest::OriginFailure::history); }, false});
    cases.push_back({"PX4.origin_failure.covariance",
                     [] { Test::origin_failure(InsSessionTest::OriginFailure::covariance); }, false});
    cases.push_back(
        {"PX4.origin_failure.heading", [] { Test::origin_failure(InsSessionTest::OriginFailure::heading); }, false});
    cases.push_back(
        {"PX4.origin_failure.tilt", [] { Test::origin_failure(InsSessionTest::OriginFailure::tilt); }, false});
    cases.push_back(
        {"PX4.origin_failure.output", [] { Test::origin_failure(InsSessionTest::OriginFailure::output); }, false});
    cases.push_back({"PX4.configured_profile", Test::configured_profile, false});
    cases.push_back({"PX4.portable_session_equivalence", Test::portable_session_equivalence, false});
    cases.push_back({"PX4.navigation_output_contract", Test::navigation_output_contract, false});
    cases.push_back({"PX4.gravity_aiding_sequence", formal_eskf::testing::gravity_aiding_sequence, false});
    cases.push_back(
        {"PX4.gravity_late_failure.gravity", [] { formal_eskf::testing::gravity_late_failure(false); }, false});
    cases.push_back(
        {"PX4.gravity_late_failure.stationary", [] { formal_eskf::testing::gravity_late_failure(true); }, false});
    cases.push_back({"PX4.zero_velocity", Test::zero_velocity, false, true, Allocation::gravity});
    cases.push_back({"PX4.gravity_startup.enabled", [] { formal_eskf::testing::gravity_startup(true); }, false, true,
                     Allocation::gravity});
    cases.push_back({"PX4.gravity_startup.disabled", [] { formal_eskf::testing::gravity_startup(false); }, false, true,
                     Allocation::gravity});
    cases.push_back({"PX4.gravity_rest.angular", [] { formal_eskf::testing::gravity_rest_producer(false); }, false,
                     true, Allocation::stationary});
    cases.push_back({"PX4.gravity_rest.vibration", [] { formal_eskf::testing::gravity_rest_producer(true); }, false,
                     true, Allocation::stationary});
    cases.push_back({"PX4.gravity_delayed_sample", formal_eskf::testing::gravity_delayed_sample, false, true,
                     Allocation::gravity_sampling});
    cases.push_back({"PX4.bias_stability", Test::bias_stability, false});
    cases.push_back({"PX4.direct_rate_profile", Test::direct_rate_profile, false, true, Allocation::direct});
    cases.push_back({"PX4.accumulated_profile", Test::accumulated_profile, false, true, Allocation::aggregate});
    cases.push_back({"PX4.barometer_disabled", Test::barometer_disabled, false, true, Allocation::barometer_off});
    cases.push_back({"PX4.origin_benchmark", Test::origin_benchmark, false, false});

    cases.push_back({"PX4.height_relative.upward", [] { formal_eskf::testing::height_relative_sign(true); }, false});
    cases.push_back({"PX4.height_relative.downward", [] { formal_eskf::testing::height_relative_sign(false); }, false});
    cases.push_back({"PX4.height_warmup.default", [] { formal_eskf::testing::height_warmup(false); }, false});
    cases.push_back({"PX4.height_warmup.extended", [] { formal_eskf::testing::height_warmup(true); }, false});
    cases.push_back({"PX4.height_source.device", [] { formal_eskf::testing::height_source_change(false); }, false});
    cases.push_back({"PX4.height_source.calibration", [] { formal_eskf::testing::height_source_change(true); }, false});
    cases.push_back({"PX4.height_loss.barometer", [] { formal_eskf::testing::height_other_source(true); }, false});
    cases.push_back({"PX4.height_loss.gnss", [] { formal_eskf::testing::height_other_source(false); }, false});
    cases.push_back(
        {"PX4.height_outliers.opposed", [] { formal_eskf::testing::height_simultaneous_outliers(false); }, false});
    cases.push_back(
        {"PX4.height_outliers.falling", [] { formal_eskf::testing::height_simultaneous_outliers(true); }, false});

    cases.push_back({"PX4.magnetic_provider_geometry", formal_eskf::testing::magnetic_provider_geometry, false, true,
                     Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.0.zero", [] { formal_eskf::testing::magnetic_declination(0, false); },
                     false, true, Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.0.saved", [] { formal_eskf::testing::magnetic_declination(0, true); },
                     false, true, Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.1.zero", [] { formal_eskf::testing::magnetic_declination(1, false); },
                     false, true, Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.1.saved", [] { formal_eskf::testing::magnetic_declination(1, true); },
                     false, true, Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.2.zero", [] { formal_eskf::testing::magnetic_declination(2, false); },
                     false, true, Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.2.saved", [] { formal_eskf::testing::magnetic_declination(2, true); },
                     false, true, Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.3.zero", [] { formal_eskf::testing::magnetic_declination(3, false); },
                     false, true, Allocation::magnetic});
    cases.push_back({"PX4.magnetic_declination.3.saved", [] { formal_eskf::testing::magnetic_declination(3, true); },
                     false, true, Allocation::magnetic});

    cases.push_back({"PX4.magnetic_lookup.success", [] { formal_eskf::testing::magnetic_lookup_timing(false); }, false,
                     true, Allocation::magnetic_model});
    cases.push_back({"PX4.magnetic_lookup.unavailable", [] { formal_eskf::testing::magnetic_lookup_timing(true); },
                     false, true, Allocation::magnetic_model});
    cases.push_back({"PX4.magnetic_missing_model", formal_eskf::testing::magnetic_missing_model, false, true,
                     Allocation::magnetic});
    cases.push_back({"PX4.magnetic_field.strength",
                     []
                     { formal_eskf::testing::magnetic_field_rejection(formal_eskf::testing::MagneticField::strength); },
                     false, true, Allocation::magnetic_model});
    cases.push_back(
        {"PX4.magnetic_field.inclination",
         [] { formal_eskf::testing::magnetic_field_rejection(formal_eskf::testing::MagneticField::inclination); },
         false, true, Allocation::magnetic_model});
    cases.push_back(
        {"PX4.magnetic_field.horizontal",
         [] { formal_eskf::testing::magnetic_field_rejection(formal_eskf::testing::MagneticField::horizontal); }, false,
         true, Allocation::magnetic_model});

    cases.push_back({"PX4.magnetic_projection", formal_eskf::testing::magnetic_projection, false, true,
                     Allocation::magnetic_model});
    cases.push_back({"PX4.magnetic_source_sequence.device.ground",
                     [] { formal_eskf::testing::magnetic_source_sequence(false, false); }, false, true,
                     Allocation::magnetic_model});
    cases.push_back({"PX4.magnetic_source_sequence.device.air",
                     [] { formal_eskf::testing::magnetic_source_sequence(false, true); }, false, true,
                     Allocation::magnetic_model});
    cases.push_back({"PX4.magnetic_source_sequence.calibration.ground",
                     [] { formal_eskf::testing::magnetic_source_sequence(true, false); }, false, true,
                     Allocation::magnetic_model});
    cases.push_back({"PX4.magnetic_source_sequence.calibration.air",
                     [] { formal_eskf::testing::magnetic_source_sequence(true, true); }, false, true,
                     Allocation::magnetic_model});

    cases.push_back({"PX4.magnetic_adoption.geographic", [] { formal_eskf::testing::magnetic_adoption(true); }, false,
                     true, Allocation::magnetic_adoption});
    cases.push_back({"PX4.magnetic_adoption.health_only", [] { formal_eskf::testing::magnetic_adoption(false); }, false,
                     true, Allocation::magnetic_adoption});

    cases.push_back({"PX4.magnetic_tilted_reset", formal_eskf::testing::magnetic_tilted_reset, false, true,
                     Allocation::magnetic_model});

    cases.push_back({"PX4.magnetic_reset_dependency", formal_eskf::testing::magnetic_reset_dependency, false, true,
                     Allocation::magnetic_model});

    return cases;
}
} // namespace

int main(int argc, char ** argv)
{
    if (argc == 2 && std::strcmp(argv[1], "--check-runner") == 0)
    {
        return check_runner() ? 0 : 1;
    }
    namespace profile = formal_eskf::px4::profile;
    std::string const profile_name = std::string(ESKF_CFG_IMU_ACCUMULATION ? "aggregate-" : "direct-") +
                                     std::to_string(1000000U / profile::input_period_us);
    auto const cases = registered_cases();

    // Existing smoke/benchmark commands remain explicit selections, never a full-suite claim.
    char const * alias = nullptr;
    if (argc == 2)
    {
        if (std::strcmp(argv[1], "--configuration") == 0)
        {
            alias = ESKF_CFG_IMU_ACCUMULATION
                        ? "PX4.accumulated_profile"
                        : (!profile::height::barometer_enabled ? "PX4.barometer_disabled" : "PX4.configured_profile");
        }
        else if (std::strcmp(argv[1], "--rate-profile") == 0)
        {
            alias = "PX4.direct_rate_profile";
        }
        else if (std::strcmp(argv[1], "--origin-benchmark") == 0)
        {
            alias = "PX4.origin_benchmark";
        }
        else if (argv[1][0] != '-')
        {
            trace_path = argv[1];
            argc = 1;
        }
    }

    bool const magnetic_variant = !ESKF_CFG_WMM || ESKF_CFG_MAG_REQUIRE_WMM || ESKF_CFG_MAG_CHECK_INCLINATION ||
                                  !ESKF_MAG_TILT || ESKF_CFG_WMM_INTERVAL_MS != 10000;
    bool const ground_variant = ESKF_CFG_GROUND_EFFECT && profile::height::barometer_enabled;
    unsigned const feature_variants = unsigned(ground_variant) + unsigned(magnetic_variant) +
                                      unsigned(!profile::height::barometer_enabled) +
                                      unsigned(!ESKF_CFG_GRAVITY_AIDING || !ESKF_ZUPT);
    bool const suite_supported =
        (ground_variant || magnetic_variant || !ESKF_CFG_GRAVITY_AIDING || !ESKF_ZUPT)
            ? (profile::height::barometer_enabled && !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000)
            : (profile::height::barometer_enabled || (!ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000));
    if (argc == 1 && (!suite_supported || feature_variants > 1))
    {
        std::fprintf(
            stderr,
            "GAP: feature-variant suite is allocated only to its direct-250 config; select individual cases.\n");
        return 2;
    }
    bool const list = argc == 2 && std::strcmp(argv[1], "--list") == 0;
    bool const select = argc == 5 && std::strcmp(argv[1], "--case") == 0 && std::strcmp(argv[3], "--profile") == 0;
    if (argc != 1 && !list && !select && alias == nullptr)
    {
        std::fprintf(stderr,
                     "Usage: %s [--list | --case ID --profile PROFILE | trace-file | "
                     "--configuration | --rate-profile | --origin-benchmark]\n",
                     argv[0]);
        return 2;
    }
    std::string_view const selected_id = alias != nullptr ? alias : (select ? argv[2] : "");
    if (select && profile_name != argv[4])
    {
        std::fprintf(stderr, "ERROR: profile does not match this binary: %s\n", argv[4]);
        return 2;
    }
    if (!valid_registry(cases))
    {
        std::fprintf(stderr, "ERROR: empty, incomplete or duplicate case registry\n");
        return 2;
    }
    bool const found = std::any_of(cases.begin(), cases.end(),
                                   [&](Case const & entry) { return entry.id == selected_id && applicable(entry); });
    if ((select || alias != nullptr) && !found)
    {
        std::fprintf(stderr, "ERROR: unknown or inapplicable case: %.*s\n", int(selected_id.size()),
                     selected_id.data());
        return 2;
    }

    unsigned passed = 0, failed = 0;
    bool const color = isatty(STDOUT_FILENO);
    for (std::size_t i = 0; i < cases.size(); ++i)
    {
        auto const & entry = cases[i];
        if (list)
        {
            std::printf("%.*s %s %s\n", int(entry.id.size()), entry.id.data(), profile_name.c_str(),
                        !applicable(entry)
                            ? "not-applicable"
                            : (entry.default_run ? (suite_supported ? "default" : "pending") : "explicit"));
        }
        else if (entry.id == selected_id || (selected_id.empty() && entry.default_run && applicable(entry)))
        {
            std::printf("RUN %.*s %s\n", int(entry.id.size()), entry.id.data(), profile_name.c_str());
            bool const success = execute_case(entry);
            passed += success ? 1 : 0;
            failed += success ? 0 : 1;
            std::printf("%s[%s]%s %.*s (%s)\n", color ? (success ? "\033[32;01m" : "\033[31;01m") : "",
                        success ? "Pass" : "Fail", color ? "\033[0m" : "", int(entry.id.size()), entry.id.data(),
                        profile_name.c_str());
        }
    }
    if (trace_file != nullptr && std::fclose(trace_file) != 0)
    {
        std::fprintf(stderr, "FAIL: close comparison trace\n");
        ++failed;
    }
    if (!list)
    {
        if (passed + failed == 0)
        {
            std::fprintf(stderr, "ERROR: no applicable tests selected\n");
            return 2;
        }
        std::printf("PX4 cases: %u passed, %u failed; configuration=%016llx\n", passed, failed,
                    static_cast<unsigned long long>(ESKF_CFG_CONFIGURATION_ID));
    }
    return failed == 0 ? 0 : 1;
}
