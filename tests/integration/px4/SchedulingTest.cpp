// SPDX-License-Identifier: BSD-3-Clause
#include "FormalEskf.hpp"
#include "SchedulingProbe.hpp"
#include "support/test_support.hpp"

#include <platforms/posix/apps.h>
#include <lockstep_scheduler/lockstep_scheduler.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/time.h>
#include <uORB/uORBManager.hpp>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_attitude.h>
#include <modules/logger/logger.h>
#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <thread>
#include <unistd.h>

// Standalone host executable, with the real PX4 platform initialization.
void init_app_map(apps_map_type &) {}

void list_builtins(apps_map_type &) {}

namespace px4
{
void init_once();
}

// Only the active Run thread may read this subscription's generation.
unsigned formal_eskf::testing::scheduling::copied_imu_generation()
{
    return FormalEskf::get_instance()->m_imu_sub.get_last_generation();
}

namespace
{
using Clock = std::chrono::steady_clock;
namespace profile = formal_eskf::px4::profile;
namespace probe = formal_eskf::testing::scheduling;
formal_eskf::test::Context checks;
std::atomic<bool> clock_paused{}, clock_pause_acknowledged{};

void expect(bool value, char const * description) { checks.expect(value, "px4 scheduling", description); }

// Simulation time follows the host clock through PX4's real simulator API.
// No hrt, timer, callback, queue or Run implementation is replaced.
class Platform
{
public:
    Platform() : m_clock([this] { advance_clock(); })
    {
        while (hrt_absolute_time() == 0)
        {
            probe::pause_ms(1);
        }
        px4::init_once();
        param_control_autosave(false); // This isolated host fixture owns no persistent vehicle parameter store.
        std::int32_t const period = profile::history::parameters.filter_interval_us;
        expect(param_set_no_notification(param_find("FESKF_DT_US"), &period) == 0, "use the packaged filter period");
    }

    ~Platform()
    {
        m_running = false;
        m_clock.join();
    }

private:
    void advance_clock()
    {
        auto const start = Clock::now();
        while (m_running.load())
        {
            auto const us =
                1000000 + std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start).count();
            timespec const stamp{us / 1000000, (us % 1000000) * 1000};
            if (clock_paused.load())
            {
                clock_pause_acknowledged = true;
            }
            else
            {
                clock_pause_acknowledged = false;
                px4_clock_settime(CLOCK_MONOTONIC, &stamp);
            }
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    }

    std::atomic<bool> m_running{true};
    std::thread m_clock;
};

int command(char const * action)
{
    char name[] = "formal_eskf";
    char argument[16]{};
    std::snprintf(argument, sizeof(argument), "%s", action);
    char * arguments[]{name, argument, nullptr};
    return FormalEskf::main(2, arguments);
}

bool snapshot(FormalEskf::Diagnostics & view)
{
    pthread_mutex_lock(&px4_modules_mutex);
    auto * owner = FormalEskf::get_instance();
    bool const copied = owner != nullptr && owner->read_diagnostics(view);
    pthread_mutex_unlock(&px4_modules_mutex);
    return copied;
}

template <typename Predicate> bool wait_for(Predicate predicate, unsigned timeout_ms = 2000)
{
    auto const deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    do
    {
        if (predicate())
        {
            return true;
        }
        probe::pause_ms(1);
    } while (Clock::now() < deadline);
    return false;
}

class Input
{
public:
    Input()
    {
        imu.accel_device_id = 41;
        imu.gyro_device_id = 43;
        imu.delta_angle_dt = imu.delta_velocity_dt = profile::input_period_us;
        imu.delta_velocity[2] = float(-9.80665 * profile::input_period_us * 1e-6);
        imu.timestamp_sample = hrt_absolute_time() - 8000;
    }

    void step()
    {
        m_next += std::chrono::microseconds(profile::input_period_us);
        std::this_thread::sleep_until(m_next);
        auto const late = Clock::now() - m_next;
        if (late > max_lateness)
        {
            max_lateness = late;
            max_lateness_sample = m_tick + 1;
        }

        imu.timestamp_sample += profile::input_period_us;
        imu.timestamp = hrt_absolute_time();
        vehicle_land_detected_s land{};
        land.timestamp = imu.timestamp_sample;
        land.landed = land.at_rest = true;
        if (aiding && m_tick % 3 == 0)
        {
            vehicle_magnetometer_s mag{};
            mag.timestamp = imu.timestamp;
            mag.timestamp_sample = imu.timestamp_sample;
            mag.device_id = 301;
            mag.magnetometer_ga[0] = .22f;
            mag.magnetometer_ga[2] = .43f;
            delivered &= m_mag.publish(mag);
            vehicle_air_data_s baro{};
            baro.timestamp = imu.timestamp;
            baro.timestamp_sample = imu.timestamp_sample;
            baro.baro_device_id = 401;
            baro.baro_alt_meter = 488.f;
            delivered &= m_baro.publish(baro);
        }
        if (aiding && m_tick % 13 == 0)
        {
            sensor_gps_s gps{};
            gps.timestamp = imu.timestamp;
            gps.timestamp_sample = imu.timestamp_sample;
            gps.device_id = 201;
            gps.fix_type = reject_gps ? 0 : 3;
            gps.satellites_used = 12;
            gps.latitude_deg = 47.397742;
            gps.longitude_deg = 8.545594;
            gps.altitude_msl_m = 488.;
            gps.altitude_ellipsoid_m = 535.;
            gps.hdop = .7f;
            gps.vdop = .9f;
            gps.eph = .7f;
            gps.epv = 1.2f;
            gps.s_variance_m_s = .2f;
            gps.vel_ned_valid = true;
            delivered &= m_gps.publish(gps);
        }
        ++m_tick;
        bool const published_land = m_land.publish(land);
        record_publication_time();
        probe::publishing_imu = true;
        delivered &= published_land && m_imu.publish(imu);
        probe::publishing_imu = false;
    }

    void advance(unsigned ticks)
    {
        for (unsigned tick = 0; tick < ticks; ++tick)
        {
            step();
        }
    }

    unsigned ticks() const { return m_tick; }

    Clock::duration max_lateness{}, max_publish_gap{};
    std::uint64_t max_publish_age_us{};
    unsigned short_intervals{}, future_samples{};
    unsigned max_lateness_sample{};
    vehicle_imu_s imu{};
    bool delivered = true;
    bool aiding{}, reject_gps{};

private:
    void record_publication_time()
    {
        std::uint64_t const now = hrt_absolute_time();
        if (now >= imu.timestamp_sample)
        {
            max_publish_age_us = std::max(max_publish_age_us, now - imu.timestamp_sample);
        }
        else
        {
            ++future_samples;
        }
        auto const publish = Clock::now();
        if (m_tick > 1)
        {
            auto const interval = publish - m_last_publish;
            max_publish_gap = std::max(max_publish_gap, interval);
            short_intervals += interval < std::chrono::microseconds(profile::input_period_us / 2);
        }
        m_last_publish = publish;
    }

    Clock::time_point m_next{Clock::now()}, m_last_publish{};
    unsigned m_tick{};
    uORB::Publication<sensor_gps_s> m_gps{ORB_ID(vehicle_gps_position)};
    uORB::Publication<vehicle_magnetometer_s> m_mag{ORB_ID(vehicle_magnetometer)};
    uORB::Publication<vehicle_air_data_s> m_baro{ORB_ID(vehicle_air_data)};
    uORB::Publication<vehicle_imu_s> m_imu{ORB_ID(vehicle_imu)};
    uORB::Publication<vehicle_land_detected_s> m_land{ORB_ID(vehicle_land_detected)};
};

void start()
{
    auto const previous = probe::completed.load();
    expect(command("start") == 0, "real CLI starts the scheduled module");
    pthread_mutex_lock(&px4_modules_mutex);
    auto * owner = FormalEskf::get_instance();
    probe::snapshot_mutex = owner != nullptr ? &owner->m_diagnostics_mutex : nullptr;
    probe::target = owner;
    probe::output_counter = owner != nullptr ? owner->m_output_perf : nullptr;
    probe::fusion_counter = owner != nullptr ? owner->m_fusion_perf : nullptr;
    pthread_mutex_unlock(&px4_modules_mutex);
    expect(wait_for([&] { return probe::completed.load() > previous; }),
           "actual work queue dispatches Run without fixture calls");
}

void stop()
{
    expect(command("stop") == 0, "real cooperative stop finishes through scheduled Run");
    expect(FormalEskf::get_instance() == nullptr && wait_for([] { return probe::writers.load() == 0; }),
           "stop releases the owner only after its in-flight Run has returned");
    auto const calls = probe::runs.load();
    probe::pause_ms(60);
    expect(probe::runs.load() == calls, "no scheduled callback runs after module destruction");
    probe::snapshot_mutex = nullptr;
    probe::target = nullptr;
}

std::uint64_t minimum_predictions(unsigned ticks)
{
    // The same warmup/progress fraction applies to each actual main-filter period.
    auto const duration = std::uint64_t(ticks) * profile::input_period_us;
    auto const retained = std::uint64_t(profile::history::fusion_delay_ms) * 1000;
    return (duration - retained) / profile::history::parameters.filter_interval_us * 2 / 3;
}

// Each case has one publisher and a fresh uORB instance. Inspect only after stop.
void check_imu_responses(Input const & input)
{
    auto const triggers = probe::imu_triggers.count.load();
    auto const responses = probe::full_response.count.load();
    expect(input.delivered && triggers == input.ticks() && triggers < probe::imu_triggers.values.size(),
           "one work-queue trigger per IMU publication");
    expect(responses > 0 && responses <= triggers && responses == probe::output_phase.count &&
               responses == probe::fast_response.count,
           "each consumed IMU has both response endpoints");
    std::printf("IMU responses: triggers=%u paired=%u unpaired=%lld\n", triggers, responses,
                static_cast<long long>(triggers) - responses);
}

void stalled_delivery()
{
    start();
    Input input;
    input.advance(350);
    FormalEskf::Diagnostics saved{}, current{};
    expect(wait_for([&] { return snapshot(saved) && saved.output_time_us == input.imu.timestamp_sample; }),
           "take the last healthy sample before the pause");
    uORB::Subscription attitude{ORB_ID(vehicle_attitude)};
    vehicle_attitude_s last{};
    expect(attitude.copy(&last) && last.timestamp_sample == saved.output_time_us && !saved.fault,
           "the independent subscriber has a current attitude");

    // Hold the owner at the next backup dispatch. No IMU or estimator timestamp
    // advances while the independent subscriber ages the retained output.
    probe::hold_run = true;
    expect(wait_for([] { return probe::entered.load(); }) && snapshot(saved), "hold the real backup writer");
    constexpr auto pause_us = profile::output::maximum_age_us + profile::backup_interval_us;
    expect(wait_for([&] { return hrt_absolute_time() > last.timestamp_sample + pause_us; }),
           "the sample exceeds its maximum age on the subscriber clock");
    expect(!attitude.updated() && snapshot(current) && current.sequence == saved.sequence &&
               current.output_time_us == last.timestamp_sample,
           "a blocked queue cannot refresh its own snapshot or the retained topic");

    // Resume the original cadence, keeping the consumer held until all missed
    // ticks have arrived. This constructs one reproducible supersession pattern.
    constexpr unsigned burst = pause_us / profile::input_period_us;
    input.advance(burst);
    probe::release_run = true;
    expect(wait_for([&] { return snapshot(current) && current.fault; }),
           "an IMU gap outside the profile stops the session");
    expect(current.session.failure_status == formal_eskf::Status::out_of_range &&
               current.session.history_fault == formal_eskf::runtime::ImuHistoryFault::discontinuity,
           "attribute the failure to a discontinuity in IMU history");
    expect(input.delivered && current.generation_loss >= saved.generation_loss + burst - 1 &&
               current.predictions == saved.predictions && current.output_time_us == saved.output_time_us &&
               !attitude.updated(),
           "the newest generation cannot stand in for missing motion or renew attitude");
    stop();
}

void scheduling()
{
    start();
    Input input;
    input.advance(350);
    FormalEskf::Diagnostics before{}, after{};
    expect(wait_for(
               [&]
               {
                   return snapshot(before) && before.predictions > minimum_predictions(350) &&
                          before.output_time_us == input.imu.timestamp_sample;
               }),
           "real IMU callbacks fill delayed histories and advance prediction");
    expect(input.delivered && !before.fault && probe::overlaps.load() == 0,
           "one work-queue writer consumes the healthy stream without reentry");

    probe::hold_run = true;
    input.step();
    expect(wait_for([] { return probe::entered.load(); }),
           "hold a genuinely running work item at an explicit test barrier");
    unsigned const calls = probe::runs.load();
    auto const sequence = before.sequence;
    // Direct mode admits a 50 ms gap. Aggregate groups are limited to 16 ms,
    // so retain room for the group's already admitted inputs before the burst.
    unsigned const extra_inputs = ESKF_CFG_IMU_ACCUMULATION ? 1 : 10;
    input.advance(extra_inputs);
    probe::pause_ms(profile::backup_interval_us / 1000 + 5);
    expect(probe::runs.load() == calls && probe::writers.load() == 1 && snapshot(after) &&
               after.sequence <= sequence + 2,
           "queued callbacks and backup expiry cannot create a second writer while the work item is held");
    probe::release_run = true;
    expect(wait_for([&] { return snapshot(after) && after.output_time_us == input.imu.timestamp_sample; }),
           "released work item consumes the newest real queued input");
    expect(!after.fault && after.generation_loss >= before.generation_loss + extra_inputs &&
               probe::overlaps.load() == 0,
           "bounded transport backlog is visible as lost generations, without concurrent integration");

    auto const committed = after.predictions;
    auto const sample = after.output_time_us;
    auto const prior_sequence = after.sequence;
    expect((after.session.capabilities.attitude.reasons & formal_eskf::runtime::InsCapabilities::stale) == 0,
           "the last admitted output is fresh before the publisher pauses");
    probe::pause_ms(140);
    snapshot(after);
    std::printf("Backup timer: elapsed_us=%llu snapshots=%llu\n",
                static_cast<unsigned long long>(hrt_absolute_time() - sample),
                static_cast<unsigned long long>(after.sequence - prior_sequence));
    expect(snapshot(after) && after.sequence > prior_sequence && after.predictions == committed &&
               after.output_time_us == sample &&
               (after.session.capabilities.attitude.reasons & formal_eskf::runtime::InsCapabilities::stale) != 0,
           "real backup timer expires output and refreshes status without fabricating prediction");
    stop();

    check_imu_responses(input);
    expect(probe::last_paired_generation == input.ticks() && probe::full_response.count + extra_inputs <= input.ticks(),
           "coalesced IMU notifications pair only the newest consumed generation");
    auto const matched = probe::full_response.count.load();
    expect(matched > 0 && matched <= probe::full_response.values.size() &&
               probe::full_response.values[matched - 1] >= profile::backup_interval_us * 1000ULL,
           "the held response includes the pause before processing resumes");
}

void timer_wakeup()
{
    // Let the real HRT worker enter its empty-queue wait before adding work.
    probe::pause_ms(100);
    hrt_call call{};
    std::atomic<std::uint64_t> fired{};
    auto const requested = hrt_absolute_time();
    hrt_call_after(
        &call, profile::backup_interval_us,
        [](void * value) { static_cast<std::atomic<std::uint64_t> *>(value)->store(hrt_absolute_time()); }, &fired);
    bool const timely = wait_for([&] { return fired.load() != 0; }, 140);
    expect(timely, "the actual empty HRT queue wakes within the backup expiry observation window");
    expect(wait_for([&] { return fired.load() != 0; }), "the independent one-shot callback eventually executes");
    hrt_cancel(&call);
    std::printf("HRT dependency: requested_us=%u observed_us=%llu\n", unsigned(profile::backup_interval_us),
                static_cast<unsigned long long>(fired.load() - requested));
}

void timer_ordering()
{
    clock_paused = true;
    expect(wait_for([] { return clock_pause_acknowledged.load(); }), "clock writer acknowledges paused time");
    hrt_call later{}, earlier{}, cancelled{};
    std::atomic<std::uint64_t> later_at{}, earlier_at{}, cancelled_at{};
    auto record = [](void * value) { static_cast<std::atomic<std::uint64_t> *>(value)->store(hrt_absolute_time()); };
    auto const epoch = hrt_absolute_time();
    hrt_call_after(&later, 200000, record, &later_at);
    hrt_call_after(&earlier, 20000, record, &earlier_at);
    hrt_call_after(&cancelled, 10000, record, &cancelled_at);
    expect(hrt_cancel_sync(&cancelled), "queued timer cancellation completes without a live callout");
    probe::pause_ms(40);
    expect(hrt_absolute_time() == epoch && later_at.load() == 0 && earlier_at.load() == 0 && cancelled_at.load() == 0,
           "host time and queue notifications cannot expire paused simulation deadlines");
    clock_paused = false;
    expect(wait_for([&] { return earlier_at.load() != 0; }, 140) && earlier_at.load() >= epoch + 20000 &&
               later_at.load() == 0,
           "inserting an earlier deadline interrupts the worker wait without firing the later timer");
    auto const rescheduled = hrt_absolute_time();
    hrt_call_after(&later, 10000, record, &later_at);
    expect(wait_for([&] { return later_at.load() != 0; }, 140) && later_at.load() >= rescheduled + 10000 &&
               cancelled_at.load() == 0,
           "rescheduling advances the next deadline and cancelled work stays cancelled");
    expect(hrt_cancel_sync(&earlier) && hrt_cancel_sync(&later), "completed timer entries can be released safely");
}

void timer_self_cancel()
{
    struct Call
    {
        hrt_call entry{};
        std::atomic<bool> done{}, joined{true};
    } call;

    hrt_call_after(
        &call.entry, 1000,
        [](void * value)
        {
            auto & current = *static_cast<Call *>(value);
            current.joined = hrt_cancel_sync(&current.entry);
            hrt_cancel(&current.entry); // Nonblocking cancellation remains valid from the callout.
            current.done = true;
        },
        &call);
    expect(wait_for([&] { return call.done.load(); }) && !call.joined.load(),
           "a callout cannot join itself and ordinary cancellation remains usable");
    expect(hrt_cancel_sync(&call.entry), "external join finishes all post-call entry accesses");
}

void lockstep_waits()
{
    LockstepScheduler scheduler;
    scheduler.set_absolute_time(1000);
    pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
    pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
    pthread_mutex_lock(&mutex);
    expect(scheduler.cond_timedwait(&condition, &mutex, 1000) == ETIMEDOUT,
           "an already elapsed deadline returns without registering a wait");
    pthread_mutex_unlock(&mutex);

    // A signalled wait and its thread must finish even when simulated time never advances again.
    std::atomic<bool> entered{};
    int result = -1;
    std::thread signalled(
        [&]
        {
            pthread_mutex_lock(&mutex);
            entered = true;
            result = scheduler.cond_timedwait(&condition, &mutex, 2000);
            pthread_mutex_unlock(&mutex);
        });
    expect(wait_for([&] { return entered.load(); }), "condition waiter reaches the registration boundary");
    pthread_mutex_lock(&mutex); // Acquires only after the waiter enters pthread_cond_wait.
    pthread_cond_signal(&condition);
    pthread_mutex_unlock(&mutex);
    signalled.join();
    expect(result == 0 && scheduler.get_absolute_time() == 1000,
           "normal notification unlinks its wait without depending on a future clock tick");
    pthread_cond_destroy(&condition);
    pthread_mutex_destroy(&mutex);

    std::atomic<bool> advancing{true};
    std::thread clock(
        [&]
        {
            while (advancing.load())
            {
                scheduler.set_absolute_time(scheduler.get_absolute_time() + 100);
                std::this_thread::sleep_for(std::chrono::microseconds(50));
            }
        });
    bool timeouts = true;
    for (unsigned iteration = 0; iteration < 100; ++iteration)
    {
        // Reuse the addresses after destruction while clock dispatch remains concurrent.
        pthread_mutex_init(&mutex, nullptr);
        pthread_cond_init(&condition, nullptr);
        pthread_mutex_lock(&mutex);
        auto const deadline = scheduler.get_absolute_time() + 200;
        int status{};
        do
        {
            status = scheduler.cond_timedwait(&condition, &mutex, deadline);
        } while (status == 0); // A POSIX condition wait may wake spuriously.
        timeouts &= status == ETIMEDOUT;
        timeouts &= scheduler.get_absolute_time() >= deadline;
        pthread_mutex_unlock(&mutex);
        pthread_cond_destroy(&condition);
        pthread_mutex_destroy(&mutex);
    }
    advancing = false;
    clock.join();
    expect(timeouts, "concurrent timeout dispatch finishes before caller mutex/condition storage is reused");

    struct CancelledWait
    {
        LockstepScheduler & scheduler;
        pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
        pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
        std::atomic<bool> entered{}, cleaned{};
    } cancelled{scheduler};

    pthread_t waiter{};
    int const created = pthread_create(
        &waiter, nullptr,
        [](void * argument) -> void *
        {
            auto & wait = *static_cast<CancelledWait *>(argument);
            pthread_mutex_lock(&wait.mutex);
            auto cleanup = [](void * value)
            {
                auto & current = *static_cast<CancelledWait *>(value);
                // Caller cleanup runs before thread exit; scheduler must already be detached.
                bool const unlocked = pthread_mutex_unlock(&current.mutex) == 0;
                bool const condition_released = pthread_cond_destroy(&current.condition) == 0;
                bool const mutex_released = pthread_mutex_destroy(&current.mutex) == 0;
                current.cleaned = unlocked && condition_released && mutex_released;
            };
            pthread_cleanup_push(cleanup, &wait);
            wait.entered = true;
            wait.scheduler.cond_timedwait(&wait.condition, &wait.mutex, wait.scheduler.get_absolute_time() + 1000000);
            pthread_cleanup_pop(1);
            return nullptr;
        },
        &cancelled);
    expect(created == 0, "create cancellation-boundary waiter");
    if (created == 0)
    {
        expect(wait_for([&] { return cancelled.entered.load(); }), "cancellation waiter reaches its condition");
        pthread_mutex_lock(&cancelled.mutex);
        pthread_mutex_unlock(&cancelled.mutex);
        expect(pthread_cancel(waiter) == 0, "request deferred POSIX cancellation of the condition wait");
        void * join_result{};
        expect(pthread_join(waiter, &join_result) == 0 && join_result == PTHREAD_CANCELED,
               "cancelled thread unlinks without another simulation tick");
        expect(cancelled.cleaned.load(), "caller cancellation cleanup can release its mutex and condition");
    }
    else
    {
        pthread_cond_destroy(&cancelled.condition);
        pthread_mutex_destroy(&cancelled.mutex);
    }
}

void lifecycle()
{
    for (unsigned repetition = 0; repetition < 4; ++repetition)
    {
        start();
        std::atomic<bool> publish{true}, delivered{true};
        std::thread producer(
            [&]
            {
                Input input;
                while (publish.load())
                {
                    input.step();
                }
                delivered = input.delivered;
            });
        FormalEskf::Diagnostics before{};
        expect(wait_for([&] { return snapshot(before) && before.predictions > 60; }),
               "new owner obtains fresh input and delayed predictions after each restart");
        probe::slow_reader = true;
        probe::reader_waiting = false;
        probe::release_reader = false;
        std::atomic<int> status{-99};
        std::thread reader(
            [&]
            {
                probe::status_reader = true;
                status = command("status");
                probe::status_reader = false;
            });
        expect(wait_for([] { return probe::reader_waiting.load(); }),
               "real status owns a copied snapshot and has released estimator synchronization");
        auto const run_count = probe::completed.load();
        probe::pause_ms(80);
        expect(probe::completed.load() > run_count + 5 && probe::overlaps.load() == 0,
               "a slow status formatter cannot hold the estimator writer");
        std::atomic<bool> stopped{};
        std::atomic<int> stop_status{-99};
        std::thread stopper(
            [&]
            {
                stop_status = command("stop");
                stopped = true;
            });
        probe::pause_ms(30);
        expect(!stopped.load(), "ModuleBase lifetime guard prevents deletion beneath the active reader");
        probe::release_reader = true;
        reader.join();
        stopper.join();
        publish = false;
        producer.join();
        probe::slow_reader = false;
        expect(status.load() == 0 && stop_status.load() == 0 && delivered.load() &&
                   FormalEskf::get_instance() == nullptr && wait_for([] { return probe::writers.load() == 0; }),
               "concurrent publisher, reader and stop finish without a retained owner");
        auto const last = probe::runs.load();
        probe::pause_ms(40);
        expect(probe::runs.load() == last, "old callbacks cannot survive into the next module lifetime");
        probe::snapshot_mutex = nullptr;
        probe::target = nullptr;
    }
}

void restart_overlap()
{
    start();
    int status{};
    std::thread stopper(
        [&]
        {
            probe::pause_waiter = true;
            status = command("stop");
        });
    expect(wait_for([] { return probe::waiter_entered.load(); }),
           "old stop waiter has requested exit and released the module lock");
    expect(wait_for([] { return FormalEskf::get_instance() == nullptr && probe::writers.load() == 0; }),
           "requested lifetime ends before its paused stop waiter returns");
    start();
    probe::release_waiter = true;
    stopper.join();
    pthread_mutex_lock(&px4_modules_mutex);
    auto * replacement = FormalEskf::get_instance();
    expect(status == 0 && replacement != nullptr && !replacement->should_exit(),
           "old stop succeeds without waiting for or stopping a replacement lifetime");
    pthread_mutex_unlock(&px4_modules_mutex);
    stop();
}

void resources()
{
    auto const startup_allocations = probe::allocation_events.load();
    start();
    expect(probe::allocation_events.load() > startup_allocations, "actual startup allocation reaches the audit hooks");
    probe::audit = true;
    Input input;
    input.advance(500);
    FormalEskf::Diagnostics view{};
    expect(wait_for([&] { return snapshot(view) && view.output_time_us == input.imu.timestamp_sample; }),
           "observe all admitted normal inputs before inspecting dependency effects");
    expect(!view.fault && view.predictions > minimum_predictions(500) && probe::allocations.load() == 0 &&
               probe::console_writes.load() == 0 && probe::file_operations.load() == 0 &&
               probe::network_writes.load() == 0 && probe::sleeps.load() == 0,
           "startup-to-steady Run performs no measured allocation, blocking I/O or explicit sleep");
    expect(probe::lock_calls.load() > 0, "actual dependency locks make the audit non-vacuous");
    auto const healthy_locks = probe::lock_calls.load();
    auto const healthy_maximum = probe::longest_lock_ns.load();

    input.imu.delta_angle_clipping = vehicle_imu_s::CLIPPING_Z;
    input.step();
    expect(wait_for([&] { return snapshot(view) && view.fault; }), "real rejected IMU reaches the latched fault path");
    auto const fault_writes = probe::console_writes.load();
    auto const fault_allocations = probe::allocations.load();
    expect(fault_writes > 0, "the real one-shot error log is a positive control for console interception");
    input.imu.delta_angle_clipping = 0;
    input.advance(30);
    expect(snapshot(view) && view.fault && view.errors == 1 && probe::console_writes.load() == fault_writes &&
               probe::allocations.load() == fault_allocations,
           "subsequent callbacks do not repeatedly log or allocate for the same terminal failure");
    probe::audit = false;
    stop();
    std::printf("Dependency audit: healthy_locks=%u max_lock_ns=%llu fault_console_writes=%u fault_allocations=%u "
                "file_calls=%u network_calls=%u sleeps=%u\n",
                healthy_locks, static_cast<unsigned long long>(healthy_maximum), fault_writes, fault_allocations,
                probe::file_operations.load(), probe::network_writes.load(), probe::sleeps.load());
}

struct Migration
{
    std::atomic<bool> done{};
    bool prepared{}, migrated{};
    std::size_t retained{}, after{}, history_length{}, stack_bytes{};
    std::uint64_t duration_ns{};
} migration;

void migrate_on_writer()
{
    pthread_attr_t attributes;
    if (pthread_getattr_np(pthread_self(), &attributes) == 0)
    {
        pthread_attr_getstacksize(&attributes, &migration.stack_bytes);
        pthread_attr_destroy(&attributes);
    }
    auto & session = FormalEskf::get_instance()->m_session;
    migration.retained = session.m_output.entries();
    migration.history_length = session.m_imu_history.configuration().imu_length;
    auto const shift = FormalEskf::vector3(600., 100., 0.);
    session.m_state.p_n = session.m_state.p_n + shift;
    migration.prepared = session.m_output.apply_reset({}, {}, shift);
    auto const & output = session.m_output.current();
    auto const main = session.frame_admission(session.m_state.p_n, session.m_state.v_n, output.time_us);
    auto const current = session.frame_admission(output.p_n, output.v_n, output.time_us);
    auto const begin = probe::wall_ns();
    migration.migrated = session.rebase_navigation(main, current) == formal_eskf::Status::success;
    migration.duration_ns = probe::wall_ns() - begin;
    migration.after = session.m_output.entries();
    migration.done = true;
}

void report_timings(char const * name, probe::Measurements & samples, std::uint64_t budget_us = 0)
{
    unsigned const count = samples.count.load();
    expect(count > 0 && count < samples.values.size(), "timing samples are present and fit fixed storage");
    if (count == 0 || count >= samples.values.size())
    {
        return;
    }

    auto const first = samples.values.begin();
    auto const last = first + count;
    std::sort(first, last);
    double const mean_ns = std::accumulate(first, last, 0.) / count;
    std::printf("%s host wall us: n=%u mean=%.3f median=%.3f p99=%.3f max=%.3f", name, count, mean_ns / 1000.,
                first[count / 2] / 1000., first[count * 99 / 100] / 1000., first[count - 1] / 1000.);
    if (budget_us != 0)
    {
        auto const late = std::upper_bound(first, last, budget_us * 1000);
        std::printf(" budget_us=%llu exceeded=%td", static_cast<unsigned long long>(budget_us), last - late);
    }
    std::printf("\n");
}

// Only the subscriber writes these observations. Read them after joining it.
struct AttitudeTiming
{
    Clock::time_point previous_read{};
    Clock::duration max_read_gap{};
    unsigned received{}, missed{}, invalid{}, stale{};
    std::uint64_t max_sample_to_stamp{}, max_stamp_to_read{}, max_age{};

    void observe(vehicle_attitude_s const & msg, unsigned skipped)
    {
        auto const read = Clock::now();
        std::uint64_t const now = hrt_absolute_time();
        if (received != 0)
        {
            max_read_gap = std::max(max_read_gap, read - previous_read);
        }
        previous_read = read;
        ++received;
        missed += skipped;
        if (msg.timestamp_sample == 0 || msg.timestamp_sample > msg.timestamp || msg.timestamp > now)
        {
            ++invalid;
            return;
        }

        auto const age = now - msg.timestamp_sample;
        max_sample_to_stamp = std::max(max_sample_to_stamp, msg.timestamp - msg.timestamp_sample);
        max_stamp_to_read = std::max(max_stamp_to_read, now - msg.timestamp);
        max_age = std::max(max_age, age);
        stale += age >= profile::output::maximum_age_us;
    }
};

void load()
{
    using ::px4::logger::Logger;
    using ::px4::logger::LogType;
    using ::px4::logger::LogWriter;
    std::int32_t const delay = 239;
    expect(param_set_no_notification(param_find("FESKF_DELAY_MS"), &delay) == 0,
           "exercise the default profile's maximum admitted history span");
    start();

    // File and thread setup must not stall a running IMU publisher.
    Logger logger(LogWriter::BackendFile, 8192, 4000, nullptr, Logger::LogMode::while_armed, false, 1.f);
    char path[] = "/tmp/formal-eskf-scheduling-XXXXXX";
    int const file = mkstemp(path);
    expect(file >= 0, "create isolated real logger output");
    if (file < 0)
    {
        stop();
        return;
    }
    close(file);
    auto & writer = logger._writer;
    bool const opened = writer.start_log_file(LogType::Full, path);
    bool const started = opened && writer._log_writer_file->thread_start() == 0;
    expect(started, "the actual logger disk thread runs concurrently with the estimator");

    probe::audit = true;
    Input input;
    input.aiding = true;
    input.advance(8500);
    FormalEskf::Diagnostics before{};
    expect(snapshot(before) && !before.fault && before.gps_position_active && before.gps_velocity_active &&
               before.magnetic_active && before.barometer_active && before.gps_updates > 10 &&
               before.mag_updates > 10 && before.baro_updates > 10 && before.position_resets > 0 &&
               before.quaternion_resets > 0,
           "real callbacks complete source qualification, initial resets and simultaneous numerical aiding");

    std::printf(
        "Aiding: predictions=%llu GNSS=%llu mag=%llu baro=%llu active=%d/%d/%d/%d resets=%u/%u\n",
        static_cast<unsigned long long>(before.predictions), static_cast<unsigned long long>(before.gps_updates),
        static_cast<unsigned long long>(before.mag_updates), static_cast<unsigned long long>(before.baro_updates),
        before.gps_position_active, before.gps_velocity_active, before.magnetic_active, before.barometer_active,
        unsigned(before.position_resets), unsigned(before.quaternion_resets));

    std::atomic<bool> reading{true};
    AttitudeTiming timing;
    unsigned reads = 0, dropped = 0;
    std::thread observer(
        [&]
        {
            uORB::Subscription sub{ORB_ID(vehicle_attitude)};
            vehicle_attitude_s attitude{};
            sub.copy(&attitude);
            while (reading.load())
            {
                FormalEskf::Diagnostics view{};
                reads += snapshot(view);
                auto const previous = sub.get_last_generation();
                if (sub.update(&attitude))
                {
                    timing.observe(attitude, sub.get_last_generation() - previous - 1);
                    if (started)
                    {
                        writer.lock();
                        dropped += !logger.write_message(LogType::Full, &attitude, sizeof(attitude));
                        writer.unlock();
                        writer.notify();
                    }
                }
                probe::pause_ms(1);
            }
        });
    std::atomic<bool> working{true};
    std::atomic<std::uint64_t> iterations{}, workload_checksum{};
    std::thread contender(
        [&]
        {
            std::uint64_t value = 1;
            while (working.load())
            {
                for (unsigned i = 0; i < 10000; ++i)
                {
                    value = value * 1664525 + 1013904223;
                }
                workload_checksum = value;
                ++iterations;
                std::this_thread::yield();
            }
        });

    input.advance(1000);
    probe::entry_action = migrate_on_writer;
    input.step();
    expect(wait_for([] { return migration.done.load(); }), "explicit rebase fixture executes on the sole writer");
    expect(migration.prepared && migration.migrated && migration.retained == migration.after &&
               migration.retained > 50 && migration.history_length == 64,
           "real migration preserves the occupied maximum-length history under concurrent readers and logging");
    input.reject_gps = true;
    input.advance(100);
    FormalEskf::Diagnostics after{};
    expect(snapshot(after) && !after.fault && after.predictions > before.predictions && after.gps_failure_flags != 0 &&
               after.origin_generation > before.origin_generation && probe::overlaps.load() == 0,
           "source rejection and migration leave the real scheduled owner making numerical progress");
    reading = working = false;
    observer.join();
    contender.join();
    if (started)
    {
        writer.thread_stop();
    }
    else if (opened)
    {
        writer.stop_log_file(LogType::Full);
    }
    unlink(path);
    expect(input.future_samples == 0 && timing.invalid == 0,
           "sample, publication stamp and independent read use ordered PX4 time");
    expect(reads > 100 && timing.received > 100 && iterations.load() != 0,
           "reader, logger delivery and independent CPU load all execute");
    expect(probe::allocations.load() == 0 && probe::console_writes.load() == 0 && probe::file_operations.load() == 0 &&
               probe::network_writes.load() == 0 && probe::sleeps.load() == 0,
           "healthy and source-rejection Run paths retain their normal-operation resource discipline");
    probe::audit = false;
    stop();
    check_imu_responses(input);
    expect(probe::output_phase.count > 1000, "IMU timings cover sustained operation");
    expect(probe::run.count > 1000 && probe::run.count == probe::completed, "all completed Runs have timings");

    std::printf("IMU publisher wakeup: max_late_us=%.3f sample=%u\n",
                std::chrono::duration<double, std::micro>(input.max_lateness).count(), input.max_lateness_sample);
    std::printf("Host delivery: max_imu_publish_gap_us=%.3f below_half_period=%u max_attitude_read_gap_us=%.3f\n",
                std::chrono::duration<double, std::micro>(input.max_publish_gap).count(), input.short_intervals,
                std::chrono::duration<double, std::micro>(timing.max_read_gap).count());
    std::printf("IMU PX4 time us: max_sample_to_publish=%llu future_samples=%u\n",
                static_cast<unsigned long long>(input.max_publish_age_us), input.future_samples);
    std::printf("Attitude PX4 time us: reads=%u invalid=%u max_sample_to_stamp=%llu max_stamp_to_read=%llu "
                "max_age=%llu stale_at_read=%u\n",
                timing.received, timing.invalid, static_cast<unsigned long long>(timing.max_sample_to_stamp),
                static_cast<unsigned long long>(timing.max_stamp_to_read),
                static_cast<unsigned long long>(timing.max_age), timing.stale);
    std::printf("Rebase host wall us: %.3f\n", migration.duration_ns / 1000.);
    report_timings("Run", probe::run, profile::input_period_us / 2);
    report_timings("Queue wait (first coalesced admission)", probe::queued);
    report_timings("Current output phase", probe::output_phase);
    report_timings("Delayed fusion phase", probe::fusion_phase);
    report_timings("IMU trigger to output phase end", probe::fast_response, profile::history::minimum_period_us);
    report_timings("IMU trigger to Run exit", probe::full_response, profile::history::minimum_period_us);
    expect(migration.stack_bytes >= profile::work_queue_stack_bytes,
           "the actual PX4 work queue receives at least its requested stack reservation");
    std::printf("Stack reservation: requested=%u actual_posix=%zu bytes; neither is measured peak use\n",
                unsigned(profile::work_queue_stack_bytes), migration.stack_bytes);
    std::printf("Load accounting: input_loss=%llu observer_loss=%u logger_loss=%u diagnostics_skipped=%llu "
                "max_lock_ns=%llu module_bytes=%zu retained=%zu reserved_history=%zu\n",
                static_cast<unsigned long long>(after.generation_loss), timing.missed, dropped,
                static_cast<unsigned long long>(after.skipped),
                static_cast<unsigned long long>(probe::longest_lock_ns.load()), sizeof(FormalEskf), migration.retained,
                migration.history_length);
}

void forced_stop()
{
    start();
    Input input;
    input.advance(80);
    probe::hold_run = true;
    input.step();
    expect(wait_for([] { return probe::entered.load(); }),
           "a real work item is still executing before stop is requested");
    // An administrative timeout must still expire while simulated time is frozen.
    clock_paused = true;
    expect(wait_for([] { return clock_pause_acknowledged.load(); }), "clock writer acknowledges paused time");
    auto const start_time = Clock::now();
    int concurrent_status{};
    std::thread concurrent([&] { concurrent_status = command("stop"); });
    int const status = command("stop");
    concurrent.join();
    auto const waited = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start_time).count();
    expect(waited >= 5000 && waited < 8000, "the five-second administrative timeout uses OS time");
    expect(status != 0 && concurrent_status != 0, "both waiting stop commands report timeout as failure");
    expect(FormalEskf::get_instance() != nullptr && probe::writers.load() == 1,
           "timeout retains the owner while its real Run is in flight");
    expect(command("start") != 0 && command("status") == 0,
           "a stopping owner remains inspectable and excludes a replacement");
    std::printf("Stop timeout: status=%d waited_ms=%lld active_writers=%u owner_retained=%d\n", status,
                static_cast<long long>(waited), probe::writers.load(), FormalEskf::get_instance() != nullptr);
    std::fflush(stdout);
    probe::release_run = true;
    expect(wait_for([] { return FormalEskf::get_instance() == nullptr && probe::writers.load() == 0; }),
           "released work safely cleans up even before simulated time resumes");
    probe::snapshot_mutex = nullptr;
    probe::target = nullptr;
    clock_paused = false;
    start();
    stop();
}

void timer_stop()
{
    start();
    Input input;
    input.advance(5);
    probe::hold_timer = true;
    input.step();
    expect(wait_for([] { return probe::timer_entered.load(); }), "real module timer enters the held callout");
    std::atomic<bool> stopped{};
    int status{};
    std::thread stopper(
        [&]
        {
            status = command("stop");
            stopped = true;
        });
    expect(wait_for([] { return probe::cancel_entered.load(); }),
           "production cleanup reaches synchronous cancellation during the held callout");
    expect(!stopped.load() && FormalEskf::get_instance() != nullptr,
           "cleanup retains the owner until the timer releases its argument and call entry");
    probe::release_timer = true;
    stopper.join();
    expect(status == 0 && wait_for([] { return probe::writers.load() == 0; }) && FormalEskf::get_instance() == nullptr,
           "timer completion permits normal owner destruction");
    auto const last = probe::runs.load();
    probe::pause_ms(60);
    expect(probe::runs.load() == last, "a completing timer cannot enqueue work after destruction");
    probe::target = nullptr;
    probe::snapshot_mutex = nullptr;
}
} // namespace

int main(int argc, char ** argv)
{
    struct Case
    {
        char const * id;
        void (*run)();
        bool applicable = true;
    };

    std::array const cases{Case{"PX4.scheduler.callbacks", scheduling},
                           Case{"PX4.scheduler.stalled_delivery", stalled_delivery},
                           Case{"PX4.scheduler.lifecycle", lifecycle},
                           Case{"PX4.scheduler.restart_overlap", restart_overlap},
                           Case{"PX4.scheduler.forced_stop", forced_stop},
                           Case{"PX4.scheduler.timer_stop", timer_stop},
                           Case{"PX4.scheduler.resources", resources},
                           Case{"PX4.scheduler.timer", timer_wakeup},
                           Case{"PX4.scheduler.timer_ordering", timer_ordering},
                           Case{"PX4.scheduler.timer_self_cancel", timer_self_cancel},
                           Case{"PX4.scheduler.lockstep_waits", lockstep_waits},
                           Case{"PX4.scheduler.load", load,
                                profile::input_period_us == 4000 && !ESKF_CFG_IMU_ACCUMULATION &&
                                    profile::height::barometer_enabled && profile::magnetic::use_model &&
                                    profile::gravity::enabled && ESKF_CFG_ZUPT}};
    char const * profile_name =
        ESKF_CFG_IMU_ACCUMULATION
            ? "aggregate-250"
            : (ESKF_CFG_INPUT_400 ? "direct-400" : (ESKF_CFG_INPUT_500 ? "direct-500" : "direct-250"));
    if (argc == 2 && std::strcmp(argv[1], "--list") == 0)
    {
        for (auto const & entry : cases)
        {
            std::printf("%s %s %s\n", entry.id, profile_name, entry.applicable ? "default" : "not-applicable");
        }
        return 0;
    }
    if (argc != 3 || std::strcmp(argv[1], "--case") != 0)
    {
        std::fprintf(stderr, "Usage: %s --list | --case ID\n", argv[0]);
        return 2;
    }
    for (auto const & entry : cases)
    {
        if (std::strcmp(entry.id, argv[2]) != 0)
        {
            continue;
        }
        if (!entry.applicable)
        {
            std::fprintf(stderr, "%s is not allocated to this compiled profile\n", entry.id);
            return 2;
        }
        std::printf("RUN %s %s configuration=%llx\n", entry.id, profile_name,
                    static_cast<unsigned long long>(ESKF_CFG_CONFIGURATION_ID));
        std::fflush(stdout);
        alarm(120);
        {
            Platform platform;
            entry.run();
        }
        expect(checks.assertions() > 0, "an empty case cannot pass");
        bool const color = isatty(STDOUT_FILENO);
        char const * result = checks.failures() == 0 ? (color ? "\033[32;1m[Pass]\033[0m" : "[Pass]")
                                                     : (color ? "\033[31;1m[Fail]\033[0m" : "[Fail]");
        std::printf("%s %s (%llu assertions)\n", result, entry.id,
                    static_cast<unsigned long long>(checks.assertions()));
        std::fflush(stdout);
        std::fflush(stderr);
        // PX4's process-global worker services outlive an individual module.
        // Each selected case has its own process; module/fixture threads were joined above.
        std::_Exit(checks.failures() == 0 ? 0 : 1);
    }
    std::fprintf(stderr, "Unknown scheduling case: %s\n", argv[2]);
    return 2;
}
