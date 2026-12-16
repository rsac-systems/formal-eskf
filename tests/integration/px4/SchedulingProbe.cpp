// SPDX-License-Identifier: BSD-3-Clause
#include "SchedulingProbe.hpp"

#include <chrono>
#include <thread>
#include <cstdarg>
#include <cstdio>
#include <new>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <drivers/drv_hrt.h>

extern "C" void module_run() asm("_ZN10FormalEskf3RunEv");
#define PROBE_FUNCTION __attribute__((no_instrument_function))

// Global PX4 services require _Exit after each isolated case. Sanitizer reports
// must terminate immediately rather than relying on an atexit error code.
extern "C" __attribute__((no_instrument_function, visibility("default"))) char const * __tsan_default_options()
{
    return "halt_on_error=1";
}

extern "C" __attribute__((no_instrument_function, visibility("default"))) char const * __ubsan_default_options()
{
    return "halt_on_error=1";
}

namespace formal_eskf::testing::scheduling
{
using Clock = std::chrono::steady_clock;
std::atomic<unsigned> writers{}, overlaps{}, runs{}, completed{};
std::atomic<bool> hold_run{}, entered{}, release_run{};
std::atomic<bool> hold_timer{}, timer_entered{}, release_timer{}, cancel_entered{};
std::atomic<hrt_callout> timer_callout{};
std::atomic<bool> slow_reader{}, reader_waiting{}, release_reader{};
std::atomic<pthread_mutex_t *> snapshot_mutex{};
thread_local bool in_run{}, status_reader{}, pause_waiter{};
std::atomic<bool> waiter_entered{}, release_waiter{};
thread_local std::uint64_t run_start{}, imu_start{};
thread_local bool publishing_imu{};
std::atomic<unsigned> last_paired_generation{};
std::atomic<bool> audit{};
std::atomic<unsigned> allocation_events{};
std::atomic<unsigned> allocations{}, console_writes{}, file_operations{}, network_writes{}, sleeps{}, lock_calls{};
std::atomic<std::uint64_t> longest_lock_ns{};

PROBE_FUNCTION void record(std::atomic<unsigned> & count)
{
    if (in_run && audit.load())
    {
        ++count;
    }
}

std::atomic<void (*)()> entry_action{};
Measurements run, queued, output_phase, fusion_phase;
Measurements imu_triggers, fast_response, full_response;
std::atomic<::px4::WorkItem *> target{};
std::atomic<perf_counter_t> output_counter{}, fusion_counter{};
std::atomic<std::uint64_t> enqueued{};
thread_local std::uint64_t output_begin{}, fusion_begin{};

PROBE_FUNCTION void sample(Measurements & values, std::uint64_t elapsed)
{
    auto const index = values.count.fetch_add(1);
    if (index < values.values.size())
    {
        values.values[index] = elapsed;
    }
}

PROBE_FUNCTION std::uint64_t wall_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

PROBE_FUNCTION void pause_ms(unsigned duration) { std::this_thread::sleep_for(std::chrono::milliseconds(duration)); }

extern "C" PROBE_FUNCTION void __cyg_profile_func_enter(void * function, void *)
{
    if (function != reinterpret_cast<void *>(&module_run))
    {
        return;
    }
    auto const arrival = enqueued.exchange(0);
    if (arrival != 0)
    {
        sample(queued, wall_ns() - arrival);
    }
    ++runs;
    if (writers.fetch_add(1) != 0)
    {
        ++overlaps;
    }
    if (hold_run.exchange(false))
    {
        entered = true;
        while (!release_run.load())
        {
            pause_ms(1);
        }
    }
    if (auto const action = entry_action.exchange(nullptr))
    {
        action();
    }
    imu_start = 0;
    run_start = wall_ns();
    in_run = true;
}

extern "C" PROBE_FUNCTION void __cyg_profile_func_exit(void * function, void *)
{
    if (function != reinterpret_cast<void *>(&module_run))
    {
        return;
    }
    in_run = false;
    auto const end = wall_ns();
    sample(run, end - run_start);
    if (imu_start != 0)
    {
        sample(full_response, end - imu_start);
    }
    --writers;
    ++completed;
}

// The barrier holds a real module timer callback; dispatch and its post-call entry access remain real.
extern "C" void __real_hrt_call_after(hrt_call *, hrt_abstime, hrt_callout, void *);
extern "C" bool __real_hrt_cancel_sync(hrt_call *);

PROBE_FUNCTION void held_timer(void * owner)
{
    hold_timer = false;
    timer_entered = true;
    while (!release_timer.load())
    {
        pause_ms(1);
    }
    timer_callout.load()(owner);
}

extern "C" PROBE_FUNCTION void __wrap_hrt_call_after(hrt_call * entry, hrt_abstime delay, hrt_callout callout,
                                                     void * owner)
{
    if (in_run && hold_timer.load())
    {
        timer_callout = callout;
        __real_hrt_call_after(entry, delay, held_timer, owner);
    }
    else
    {
        __real_hrt_call_after(entry, delay, callout, owner);
    }
}

extern "C" PROBE_FUNCTION bool __wrap_hrt_cancel_sync(hrt_call * entry)
{
    cancel_entered = true;
    return __real_hrt_cancel_sync(entry);
}

// Observe actual queue admission and perf boundaries; always call the pinned implementation.
extern "C" void real_queue_add(::px4::WorkQueue *,
                               ::px4::WorkItem *) asm("__real__ZN3px49WorkQueue3AddEPNS_8WorkItemE");
extern "C" PROBE_FUNCTION void
wrap_queue_add(::px4::WorkQueue * queue, ::px4::WorkItem * item) asm("__wrap__ZN3px49WorkQueue3AddEPNS_8WorkItemE");

extern "C" PROBE_FUNCTION void wrap_queue_add(::px4::WorkQueue * queue, ::px4::WorkItem * item)
{
    if (item == target.load())
    {
        auto const now = wall_ns();
        if (publishing_imu)
        {
            sample(imu_triggers, now);
        }
        std::uint64_t empty = 0;
        enqueued.compare_exchange_strong(empty, now);
    }
    real_queue_add(queue, item);
}

extern "C" void __real_perf_begin(perf_counter_t);
extern "C" void __real_perf_end(perf_counter_t);

extern "C" PROBE_FUNCTION void __wrap_perf_begin(perf_counter_t counter)
{
    if (in_run && counter == output_counter.load())
    {
        output_begin = wall_ns();
    }
    if (in_run && counter == fusion_counter.load())
    {
        fusion_begin = wall_ns();
    }
    __real_perf_begin(counter);
}

extern "C" PROBE_FUNCTION void __wrap_perf_end(perf_counter_t counter)
{
    __real_perf_end(counter);
    if (in_run && counter == output_counter.load())
    {
        auto const end = wall_ns();
        sample(output_phase, end - output_begin);

        // The pinned uORB publisher notifies under the same lock used for copy.
        // Pair the actual copied generation, even if multiple wakes coalesced.
        unsigned const generation = copied_imu_generation();
        if (generation > last_paired_generation && generation <= imu_triggers.count &&
            generation <= imu_triggers.values.size() && imu_triggers.values[generation - 1] <= output_begin)
        {
            last_paired_generation = generation;
            imu_start = imu_triggers.values[generation - 1];
            sample(fast_response, end - imu_start);
        }
    }
    if (in_run && counter == fusion_counter.load())
    {
        sample(fusion_phase, wall_ns() - fusion_begin);
    }
}

extern "C" int __real_pthread_mutex_unlock(pthread_mutex_t *);

extern "C" PROBE_FUNCTION int __wrap_pthread_mutex_unlock(pthread_mutex_t * mutex)
{
    int const result = __real_pthread_mutex_unlock(mutex);
    if (status_reader && slow_reader.load() && mutex == snapshot_mutex.load())
    {
        reader_waiting = true;
        while (!release_reader.load())
        {
            pause_ms(1);
        }
    }
    return result;
}

extern "C" void * __real_malloc(std::size_t);
extern "C" void * __real_calloc(std::size_t, std::size_t);
extern "C" void * __real_realloc(void *, std::size_t);
extern "C" int __real_fputs(char const *, FILE *);
extern "C" int __real_open(char const *, int, ...);
extern "C" FILE * __real_fopen(char const *, char const *);
extern "C" ssize_t __real_write(int, void const *, std::size_t);
extern "C" ssize_t __real_send(int, void const *, std::size_t, int);
extern "C" int __real_nanosleep(timespec const *, timespec *);
extern "C" int __real_pthread_mutex_lock(pthread_mutex_t *);

extern "C" PROBE_FUNCTION void * __wrap_malloc(std::size_t size)
{
    ++allocation_events;
    record(allocations);
    return __real_malloc(size);
}

extern "C" PROBE_FUNCTION void * __wrap_calloc(std::size_t count, std::size_t size)
{
    ++allocation_events;
    record(allocations);
    return __real_calloc(count, size);
}

extern "C" PROBE_FUNCTION void * __wrap_realloc(void * pointer, std::size_t size)
{
    ++allocation_events;
    record(allocations);
    return __real_realloc(pointer, size);
}

extern "C" void * real_new(std::size_t) asm("__real__Znwm");
extern "C" void * real_array_new(std::size_t) asm("__real__Znam");
extern "C" void * real_nothrow_new(std::size_t, std::nothrow_t const &) asm("__real__ZnwmRKSt9nothrow_t");
extern "C" void * real_nothrow_array_new(std::size_t, std::nothrow_t const &) asm("__real__ZnamRKSt9nothrow_t");
extern "C" PROBE_FUNCTION void * wrap_new(std::size_t) asm("__wrap__Znwm");
extern "C" PROBE_FUNCTION void * wrap_array_new(std::size_t) asm("__wrap__Znam");
extern "C" PROBE_FUNCTION void * wrap_nothrow_new(std::size_t,
                                                  std::nothrow_t const &) asm("__wrap__ZnwmRKSt9nothrow_t");
extern "C" PROBE_FUNCTION void * wrap_nothrow_array_new(std::size_t,
                                                        std::nothrow_t const &) asm("__wrap__ZnamRKSt9nothrow_t");

extern "C" PROBE_FUNCTION void * wrap_new(std::size_t size)
{
    ++allocation_events;
    record(allocations);
    return real_new(size);
}

extern "C" PROBE_FUNCTION void * wrap_array_new(std::size_t size)
{
    ++allocation_events;
    record(allocations);
    return real_array_new(size);
}

extern "C" PROBE_FUNCTION void * wrap_nothrow_new(std::size_t size, std::nothrow_t const & tag)
{
    ++allocation_events;
    record(allocations);
    return real_nothrow_new(size, tag);
}

extern "C" PROBE_FUNCTION void * wrap_nothrow_array_new(std::size_t size, std::nothrow_t const & tag)
{
    ++allocation_events;
    record(allocations);
    return real_nothrow_array_new(size, tag);
}

extern "C" PROBE_FUNCTION int __wrap_fputs(char const * text, FILE * stream)
{
    record(console_writes);
    return __real_fputs(text, stream);
}

extern "C" PROBE_FUNCTION int __wrap_open(char const * path, int flags, ...)
{
    record(file_operations);
    if ((flags & O_CREAT) != 0 || (flags & O_TMPFILE) == O_TMPFILE)
    {
        va_list args;
        va_start(args, flags);
        int const mode = va_arg(args, int);
        va_end(args);
        return __real_open(path, flags, mode);
    }
    return __real_open(path, flags);
}

extern "C" PROBE_FUNCTION FILE * __wrap_fopen(char const * path, char const * mode)
{
    record(file_operations);
    return __real_fopen(path, mode);
}

extern "C" PROBE_FUNCTION ssize_t __wrap_write(int descriptor, void const * data, std::size_t size)
{
    record(descriptor == STDOUT_FILENO || descriptor == STDERR_FILENO ? console_writes : file_operations);
    return __real_write(descriptor, data, size);
}

extern "C" PROBE_FUNCTION ssize_t __wrap_send(int descriptor, void const * data, std::size_t size, int flags)
{
    record(network_writes);
    return __real_send(descriptor, data, size, flags);
}

extern "C" PROBE_FUNCTION int __wrap_nanosleep(timespec const * request, timespec * remaining)
{
    record(sleeps);
    if (pause_waiter)
    {
        waiter_entered = true;
        timespec const interval{0, 1000000};
        while (!release_waiter.load())
        {
            __real_nanosleep(&interval, nullptr);
        }
        pause_waiter = false;
    }
    return __real_nanosleep(request, remaining);
}

extern "C" PROBE_FUNCTION int __wrap_pthread_mutex_lock(pthread_mutex_t * mutex)
{
    bool const measured = in_run && audit.load();
    auto const start = measured ? wall_ns() : 0;
    int const result = __real_pthread_mutex_lock(mutex);
    if (measured)
    {
        ++lock_calls;
        auto const duration = wall_ns() - start;
        auto previous = longest_lock_ns.load();
        while (previous < duration && !longest_lock_ns.compare_exchange_weak(previous, duration))
        {
        }
    }
    return result;
}

} // namespace formal_eskf::testing::scheduling
