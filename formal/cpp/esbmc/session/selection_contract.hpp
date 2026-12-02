// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "observation_frame.hpp"
#include "timing_oracle.hpp"

namespace selection_proof
{
using observation_configuration_proof::RingMetadata;
using observation_configuration_proof::same_stamp;
using observation_configuration_proof::same_timeline;
using session_proof::Context;
using session_proof::Layout;
using session_proof::Observations;

unsigned same(Observations::GnssObservation const & a, Observations::GnssObservation const & b)
{
    return observation_configuration_proof::same_gnss(a, b);
}

unsigned same(Observations::MagneticObservation const & a, Observations::MagneticObservation const & b)
{
    return same_stamp(a, b) & geographic_frame_proof::same_matrix(a.sample.field_b, b.sample.field_b);
}

unsigned same(Observations::BarometerObservation const & a, Observations::BarometerObservation const & b)
{
    return same_stamp(a, b) & geographic_frame_proof::same(a.sample.altitude_m, b.sample.altitude_m);
}

unsigned frame_slot(unsigned watched)
{
#ifdef FORMAL_ESKF_PROOF_SELECTION_WATCH
    static_assert(FORMAL_ESKF_PROOF_SELECTION_WATCH >= 0 && FORMAL_ESKF_PROOF_SELECTION_WATCH < 128);
    __ESBMC_assume(watched == FORMAL_ESKF_PROOF_SELECTION_WATCH);
    return FORMAL_ESKF_PROOF_SELECTION_WATCH;
#else
    return watched;
#endif
}

// One arbitrary physical slot from each ring. The query quantifies slot over
// 0..127, so these projections cover active and inactive backing slots alike.
struct ObservationFrame
{
    unsigned slot;
    Observations::GnssObservation gnss;
    Observations::MagneticObservation magnetic;
    Observations::BarometerObservation barometer;
    Observations::ContextRecord context;
    RingMetadata gnss_ring, magnetic_ring, barometer_ring, context_ring;
    Observations::Timeline gnss_time, magnetic_time, barometer_time;
    formal_eskf::runtime::ObservationTiming timing;
    formal_eskf::runtime::ImuTiming filter;
    formal_eskf::runtime::TimingConfiguration configuration;
    std::uint64_t barometer_push, seed, latest, fusion, advanced;
    double average;
    bool configured;

    ObservationFrame(Observations const & owner, unsigned watched)
        : slot(frame_slot(watched)), gnss(owner.m_gnss.m_samples[slot % Layout::gnss_capacity]),
          magnetic(owner.m_magnetic.m_samples[slot % Layout::magnetic_capacity]),
          barometer(owner.m_barometer.m_samples[slot]), context(owner.m_context.m_samples[slot]),
          gnss_ring(owner.m_gnss), magnetic_ring(owner.m_magnetic), barometer_ring(owner.m_barometer),
          context_ring(owner.m_context), gnss_time(owner.m_gnss_time), magnetic_time(owner.m_magnetic_time),
          barometer_time(owner.m_barometer_time), timing(owner.m_timing), filter(owner.m_filter_timing),
          configuration(owner.m_configuration), barometer_push(owner.m_barometer_push_time_us),
          seed(owner.m_seed_time_us), latest(owner.m_latest_time_us), fusion(owner.m_fusion_time_us),
          advanced(owner.m_advanced_at_us), average(owner.m_average_period_us), configured(owner.m_configured)
    {
        static_assert(Layout::barometer_capacity == 128 && Layout::context_capacity == 128);
    }

    void check(Observations const & owner) const
    {
        __ESBMC_assert(same(owner.m_gnss.m_samples[slot % Layout::gnss_capacity], gnss),
                       "Selection retains every payload field in all physical slots except retired timestamps");
        __ESBMC_assert(same(owner.m_magnetic.m_samples[slot % Layout::magnetic_capacity], magnetic),
                       "Selection retains every payload field in all physical slots except retired timestamps");
        __ESBMC_assert(same(owner.m_barometer.m_samples[slot], barometer),
                       "Selection retains every payload field in all physical slots except retired timestamps");
        __ESBMC_assert(observation_configuration_proof::same_context(owner.m_context.m_samples[slot], context),
                       "Selection retains every payload field in all physical slots except retired timestamps");

        __ESBMC_assert(
            gnss_ring.unchanged(owner.m_gnss),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            magnetic_ring.unchanged(owner.m_magnetic),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            barometer_ring.unchanged(owner.m_barometer),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            context_ring.unchanged(owner.m_context),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            same_timeline(owner.m_gnss_time, gnss_time),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            same_timeline(owner.m_magnetic_time, magnetic_time),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            same_timeline(owner.m_barometer_time, barometer_time),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            construction_proof::same_observation_timing(owner.m_timing, timing),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            imu_proof::same_timing(owner.m_filter_timing, filter),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            timing_proof::same(owner.m_configuration, configuration),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            owner.m_barometer_push_time_us == barometer_push,
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            owner.m_seed_time_us == seed,
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            owner.m_latest_time_us == latest,
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            owner.m_fusion_time_us == fusion,
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            owner.m_advanced_at_us == advanced,
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            geographic_frame_proof::same(owner.m_average_period_us, average),
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
        __ESBMC_assert(
            owner.m_configured == configured,
            "Selection preserves complete configuration and source epochs outside its permitted ring cursor");
    }
};

template <std::size_t Capacity, typename Ring> void assume_ring(Ring & ring)
{
    // ObservationHistory constructs each private ring at its template capacity.
    // Its configure/seed/reset APIs never select a different active length.
    __ESBMC_assume(ring.m_length == Capacity);
    __ESBMC_assume(ring.m_count <= Capacity && ring.m_oldest < Capacity);
    __ESBMC_assume(ring.m_write == (ring.m_oldest + ring.m_count) % Capacity);
    // Materialize exactly the equality-constrained metadata. This preserves all
    // admitted states while avoiding a symbolic divider in every loop iteration.
    ring.m_length = Capacity;
    ring.m_write = (ring.m_oldest + ring.m_count) % Capacity;
}
} // namespace selection_proof

#ifdef FORMAL_ESKF_PROOF_OBSERVATION_SOURCE
static_assert(FORMAL_ESKF_PROOF_OBSERVATION_SOURCE >= 0 && FORMAL_ESKF_PROOF_OBSERVATION_SOURCE < 3);

namespace selection_proof
{
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
using Selected = Observations::GnssObservation;
constexpr std::size_t capacity = Layout::gnss_capacity;
#define SELECTED_RING m_gnss
#define SELECTED_TIME m_gnss_time
#define POP_SOURCE pop_gnss
#define EXPECTED_RING gnss_ring
#define EXPECTED_TIME gnss_time
#define EXPECTED_SLOT gnss
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
using Selected = Observations::MagneticObservation;
constexpr std::size_t capacity = Layout::magnetic_capacity;
#define SELECTED_RING m_magnetic
#define SELECTED_TIME m_magnetic_time
#define POP_SOURCE pop_magnetic
#define EXPECTED_RING magnetic_ring
#define EXPECTED_TIME magnetic_time
#define EXPECTED_SLOT magnetic
#else
using Selected = Observations::BarometerObservation;
constexpr std::size_t capacity = Layout::barometer_capacity;
#define SELECTED_RING m_barometer
#define SELECTED_TIME m_barometer_time
#define POP_SOURCE pop_barometer
#define EXPECTED_RING barometer_ring
#define EXPECTED_TIME barometer_time
#define EXPECTED_SLOT barometer
#endif

using Ring = formal_eskf::runtime::RingBuffer<Selected, capacity>;

// Independent fieldwise snapshot: do not repeat production aggregate-copy
// lowering in the expected value or hide a nested copy error on both sides.
inline Selected read_fields(Selected const & input)
{
    Selected result;
    result.time_us = input.time_us;
    result.arrival_time_us = input.arrival_time_us;
    result.residual_delay_us = input.residual_delay_us;
    result.half_period_us = input.half_period_us;
    result.generation = input.generation;
    result.sample.stamp.time_us = input.sample.stamp.time_us;
    result.sample.stamp.source.device_id = input.sample.stamp.source.device_id;
    result.sample.stamp.source.calibration_count = input.sample.stamp.source.calibration_count;
    result.sample.stamp.source.logical_stream_id = input.sample.stamp.source.logical_stream_id;
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
    result.sample.latitude_deg = input.sample.latitude_deg;
    result.sample.longitude_deg = input.sample.longitude_deg;
    result.sample.altitude_msl_m = input.sample.altitude_msl_m;
    result.sample.altitude_ellipsoid_m = input.sample.altitude_ellipsoid_m;
    result.sample.horizontal_accuracy_m = input.sample.horizontal_accuracy_m;
    result.sample.vertical_accuracy_m = input.sample.vertical_accuracy_m;
    result.sample.speed_accuracy_m_s = input.sample.speed_accuracy_m_s;
    result.sample.hdop = input.sample.hdop;
    result.sample.vdop = input.sample.vdop;
    result.sample.fix_type = input.sample.fix_type;
    result.sample.satellites = input.sample.satellites;
    result.sample.velocity_valid = input.sample.velocity_valid;
    result.sample.spoofed = input.sample.spoofed;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        result.sample.velocity_n(axis) = input.sample.velocity_n(axis);
    }
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        result.sample.field_b(axis) = input.sample.field_b(axis);
    }
#else
    result.sample.altitude_m = input.sample.altitude_m;
#endif
    return result;
}

// Separate coefficients keep each solver query independent. Their conjunction
// is the same complete typed equality used by the native full-loop oracle.
inline void check_fields(Selected const & a, Selected const & b, char const * description)
{
    __ESBMC_assert(a.time_us == b.time_us, description);
    __ESBMC_assert(a.arrival_time_us == b.arrival_time_us, description);
    __ESBMC_assert(a.residual_delay_us == b.residual_delay_us, description);
    __ESBMC_assert(a.half_period_us == b.half_period_us, description);
    __ESBMC_assert(a.generation == b.generation, description);
    __ESBMC_assert(a.sample.stamp.time_us == b.sample.stamp.time_us, description);
    __ESBMC_assert(a.sample.stamp.source.device_id == b.sample.stamp.source.device_id, description);
    __ESBMC_assert(a.sample.stamp.source.calibration_count == b.sample.stamp.source.calibration_count, description);
    __ESBMC_assert(a.sample.stamp.source.logical_stream_id == b.sample.stamp.source.logical_stream_id, description);
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
    __ESBMC_assert(geographic_frame_proof::same(a.sample.latitude_deg, b.sample.latitude_deg), description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.longitude_deg, b.sample.longitude_deg), description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.altitude_msl_m, b.sample.altitude_msl_m), description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.altitude_ellipsoid_m, b.sample.altitude_ellipsoid_m),
                   description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.horizontal_accuracy_m, b.sample.horizontal_accuracy_m),
                   description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.vertical_accuracy_m, b.sample.vertical_accuracy_m),
                   description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.speed_accuracy_m_s, b.sample.speed_accuracy_m_s), description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.hdop, b.sample.hdop), description);
    __ESBMC_assert(geographic_frame_proof::same(a.sample.vdop, b.sample.vdop), description);
    __ESBMC_assert(a.sample.fix_type == b.sample.fix_type, description);
    __ESBMC_assert(a.sample.satellites == b.sample.satellites, description);
    __ESBMC_assert(a.sample.velocity_valid == b.sample.velocity_valid, description);
    __ESBMC_assert(a.sample.spoofed == b.sample.spoofed, description);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(geographic_frame_proof::same(a.sample.velocity_n(axis), b.sample.velocity_n(axis)), description);
    }
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(geographic_frame_proof::same(a.sample.field_b(axis), b.sample.field_b(axis)), description);
    }
#else
    __ESBMC_assert(geographic_frame_proof::same(a.sample.altitude_m, b.sample.altitude_m), description);
#endif
}

} // namespace selection_proof
#endif
