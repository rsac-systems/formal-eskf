// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cstdint>
#include <atomic>
#include <pthread.h>
#include <uORB/uORB.h>

namespace formal_eskf::testing
{
// The native fixture owns the clock and assertion report for each isolated case.
extern std::uint64_t clock_us;
void expect(bool condition, char const * description);

void configuration_boundaries();
void configuration_precedence();
void configuration_restart();

struct DependencyFailures
{
    pthread_mutex_t * init_mutex{};
    pthread_mutex_t * lock_mutex{};
    pthread_mutex_t * trylock_mutex{};
    orb_id_t publication{};
    orb_id_t first_write{};
    char const * perf_name{};
    bool allocation{}, perf{}, callback{};
    unsigned allocation_failures{}, callback_failures{};
};

extern DependencyFailures dependency_failures;
extern thread_local std::atomic<bool> * module_lock_probe;
unsigned live_module_perf_counters();
void lifecycle_commands();
void lifecycle_resources();
void lifecycle_publication(orb_id_t topic, bool allocation_failure);
void input_imu();
void input_gnss();
void input_magnetic();
void input_air_data();
void input_context();
} // namespace formal_eskf::testing
