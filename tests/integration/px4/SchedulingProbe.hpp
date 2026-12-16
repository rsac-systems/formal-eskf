// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <pthread.h>
#include <lib/perf/perf_counter.h>

namespace px4
{
class WorkItem;
class WorkQueue;
} // namespace px4

namespace formal_eskf::testing::scheduling
{
extern std::atomic<unsigned> writers, overlaps, runs, completed;
extern std::atomic<bool> hold_run, entered, release_run;
extern std::atomic<bool> hold_timer, timer_entered, release_timer, cancel_entered;
extern std::atomic<bool> slow_reader, reader_waiting, release_reader;
extern std::atomic<pthread_mutex_t *> snapshot_mutex;
extern thread_local bool status_reader, pause_waiter;
extern std::atomic<bool> waiter_entered, release_waiter;
extern std::atomic<bool> audit;
extern std::atomic<unsigned> allocation_events;
extern std::atomic<unsigned> allocations, console_writes, file_operations, network_writes, sleeps, lock_calls;
extern std::atomic<std::uint64_t> longest_lock_ns;
extern std::atomic<void (*)()> entry_action;

struct Measurements
{
    std::array<std::uint64_t, 20000> values{};
    std::atomic<unsigned> count{};
};

extern Measurements run, queued, output_phase, fusion_phase;
extern Measurements imu_triggers, fast_response, full_response;
extern thread_local bool publishing_imu;
extern std::atomic<unsigned> last_paired_generation;
unsigned copied_imu_generation();
extern std::atomic<::px4::WorkItem *> target;
extern std::atomic<perf_counter_t> output_counter, fusion_counter;
std::uint64_t wall_ns();
void pause_ms(unsigned duration);
} // namespace formal_eskf::testing::scheduling
