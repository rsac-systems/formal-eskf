// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "FormalEskf.hpp"

#include <cstdint>
#include <atomic>
#include <pthread.h>
#include <uORB/uORB.h>

namespace formal_eskf::testing
{
// The native fixture owns the clock and assertion report for each isolated case.
extern std::uint64_t clock_us;
void expect(bool condition, char const * description);

// Real cold-start input fixture; aiding/context publications remain explicit.
class ImuFixture
{
public:
    ImuFixture();
    void step(std::uint32_t elapsed_us = 4000);

    FormalEskf filter;
    vehicle_imu_s imu{.timestamp_sample = clock_us};
    uORB::Publication<vehicle_imu_s> publication{ORB_ID(vehicle_imu)};
};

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
void timing_history();
void timing_offsets();
void timing_gnss_schedule();
void timing_burst(bool capacity_fault);
void timing_transport();
void timing_retained_age(std::uint64_t age_us);

enum class TimingFault
{
    output_expiry,
    oversized_gap,
    history_epoch
};

void timing_fault(TimingFault kind);
} // namespace formal_eskf::testing
