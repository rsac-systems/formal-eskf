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
    void step(std::uint32_t elapsed_us = formal_eskf::px4::profile::input_period_us);

    FormalEskf filter;
    vehicle_imu_s imu{.timestamp_sample = clock_us};
    uORB::Publication<vehicle_imu_s> publication{ORB_ID(vehicle_imu)};
};

enum class FailureInput
{
    nonfinite,
    period,
    duplicate
};
void failure_input(FailureInput kind, bool mature);
void service_failure_composition();

void consumer_manual_heading();

void diagnostic_noninterference();
void diagnostic_logger_loss();

void gravity_startup(bool parameter_enabled);
void gravity_rest_producer(bool vibration);
void gravity_delayed_sample();
void gravity_aiding_sequence();
void gravity_late_failure(bool stationary);

void magnetic_declination(unsigned mask, bool nonzero);
void magnetic_provider_geometry();
void magnetic_projection();
void magnetic_tilted_reset();
void magnetic_reset_dependency();
void magnetic_adoption(bool geographic);
void magnetic_source_sequence(bool calibration, bool airborne);
void magnetic_lookup_timing(bool unavailable);
void magnetic_missing_model();
enum class MagneticField
{
    strength,
    inclination,
    horizontal
};
void magnetic_field_rejection(MagneticField scenario);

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

enum class ImuFailure
{
    duplicate,
    nonfinite,
    gyro_clipped,
    unknown_clipping,
    oversized_gap,
    reset_variance
};

void imu_reset_commit(bool accel, bool gyro);
void imu_change_failure(ImuFailure failure);
void imu_source_history();
void imu_clipping_health();
void imu_noise_prediction(unsigned clipping, bool prior_fault);
void imu_noise_recovery();
void imu_peaks_and_holds();

enum class ProfileTiming
{
    nominal,
    minimum,
    maximum,
    jitter
};
void profile_timing(ProfileTiming timing);
void profile_fault(bool feedback);
void profile_aggregate_motion();
void profile_source();

enum class GnssCheck
{
    satellites,
    pdop,
    horizontal_accuracy,
    vertical_accuracy,
    speed_accuracy,
    horizontal_drift,
    vertical_drift,
    horizontal_speed,
    vertical_speed,
    spoofed
};

void gnss_quality_check(GnssCheck check, bool enabled);
void gnss_quality_recovery();
void gnss_quality_initial();

enum class GnssInvalid
{
    fix,
    velocity_unavailable,
    latitude,
    dop,
    nonfinite_accuracy,
    negative_accuracy,
    nonfinite_velocity
};
void gnss_mandatory(GnssInvalid kind);
void gnss_source_recovery();
void gnss_late_failure();
void gnss_noise(float position_sigma, float velocity_sigma, bool rotating = false);
enum class GnssLoss
{
    outage,
    quality,
    innovation
};
void gnss_loss_recovery(GnssLoss kind);
void gnss_group_rejection(bool reject_position);
void height_warmup(bool extended);
void height_relative_sign(bool upward);
void height_source_change(bool calibration, bool protection = false);
void ground_effect_residual(bool upward, bool outlier);
void ground_effect_reference();
void ground_effect_limited();
void ground_effect_excluded();
void height_other_source(bool lose_barometer);
void height_simultaneous_outliers(bool falling);
} // namespace formal_eskf::testing
