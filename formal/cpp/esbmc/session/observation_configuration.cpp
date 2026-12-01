// SPDX-License-Identifier: BSD-3-Clause

#include "timing_oracle.hpp"
#include "parameter_frame.hpp"

#ifndef FORMAL_ESKF_PROOF_OBSERVATION_FRAME
#define FORMAL_ESKF_PROOF_OBSERVATION_FRAME 0
#endif

namespace observation_configuration_proof
{
using geographic_frame_proof::same;
using session_proof::Layout;
using session_proof::Observations;

unsigned same_source(Observations::Source const & a, Observations::Source const & b)
{
    return (a.device_id == b.device_id) & (a.calibration_count == b.calibration_count) &
           (a.logical_stream_id == b.logical_stream_id);
}

unsigned same_timeline(Observations::Timeline const & a, Observations::Timeline const & b)
{
    return same_source(a.source, b.source) & (a.sample_time_us == b.sample_time_us) &
           (a.arrival_time_us == b.arrival_time_us) & (a.admitted_time_us == b.admitted_time_us) &
           (a.selection_time_us == b.selection_time_us) & (a.generation == b.generation);
}

template <typename Observation> unsigned same_stamp(Observation const & a, Observation const & b)
{
    return same_source(a.sample.stamp.source, b.sample.stamp.source) &
           (a.sample.stamp.time_us == b.sample.stamp.time_us) & (a.time_us == b.time_us) &
           (a.arrival_time_us == b.arrival_time_us) & (a.residual_delay_us == b.residual_delay_us) &
           (a.half_period_us == b.half_period_us) & (a.generation == b.generation);
}

unsigned same_gnss(Observations::GnssObservation const & a, Observations::GnssObservation const & b)
{
    auto const & x = a.sample;
    auto const & y = b.sample;
    return same_stamp(a, b) & same(x.latitude_deg, y.latitude_deg) & same(x.longitude_deg, y.longitude_deg) &
           same(x.altitude_msl_m, y.altitude_msl_m) & same(x.altitude_ellipsoid_m, y.altitude_ellipsoid_m) &
           geographic_frame_proof::same_matrix(x.velocity_n, y.velocity_n) &
           same(x.horizontal_accuracy_m, y.horizontal_accuracy_m) & same(x.vertical_accuracy_m, y.vertical_accuracy_m) &
           same(x.speed_accuracy_m_s, y.speed_accuracy_m_s) & same(x.hdop, y.hdop) & same(x.vdop, y.vdop) &
           (x.fix_type == y.fix_type) & (x.satellites == y.satellites) & (x.velocity_valid == y.velocity_valid) &
           (x.spoofed == y.spoofed);
}

unsigned same_context(Observations::ContextRecord const & a, Observations::ContextRecord const & b)
{
    return (a.time_us == b.time_us) & (a.land_time_us == b.land_time_us) & (a.vehicle_time_us == b.vehicle_time_us) &
           (a.land_known == b.land_known) & (a.landed == b.landed) & (a.at_rest == b.at_rest) &
           (a.in_ground_effect == b.in_ground_effect) & (a.vehicle_known == b.vehicle_known) & (a.armed == b.armed) &
           (a.fixed_wing == b.fixed_wing);
}

struct RingMetadata
{
    std::size_t length, count, oldest, write;

    template <typename Ring>
    explicit RingMetadata(Ring const & ring)
        : length(ring.m_length), count(ring.m_count), oldest(ring.m_oldest), write(ring.m_write)
    {
    }

    template <typename Ring> bool unchanged(Ring const & ring) const
    {
        return length == ring.m_length && count == ring.m_count && oldest == ring.m_oldest && write == ring.m_write;
    }
};

bool check_configuration(Observations & owner, formal_eskf::runtime::TimingParameters request)
{
#if FORMAL_ESKF_PROOF_OBSERVATION_FRAME
    RingMetadata const gnss_metadata(owner.m_gnss), magnetic_metadata(owner.m_magnetic),
        barometer_metadata(owner.m_barometer), context_metadata(owner.m_context);
    Observations::GnssObservation gnss[Layout::gnss_capacity];
    Observations::MagneticObservation magnetic[Layout::magnetic_capacity];
    Observations::BarometerObservation barometer[Layout::barometer_capacity];
    Observations::ContextRecord context[Layout::context_capacity];
    for (unsigned slot = 0; slot < Layout::gnss_capacity; ++slot)
    {
        gnss[slot] = owner.m_gnss.m_samples[slot];
    }
    for (unsigned slot = 0; slot < Layout::magnetic_capacity; ++slot)
    {
        magnetic[slot] = owner.m_magnetic.m_samples[slot];
    }
    for (unsigned slot = 0; slot < Layout::barometer_capacity; ++slot)
    {
        barometer[slot] = owner.m_barometer.m_samples[slot];
    }
    for (unsigned slot = 0; slot < Layout::context_capacity; ++slot)
    {
        context[slot] = owner.m_context.m_samples[slot];
    }
    auto const gnss_time = owner.m_gnss_time;
    auto const magnetic_time = owner.m_magnetic_time;
    auto const barometer_time = owner.m_barometer_time;
    auto const timing = owner.m_timing;
    auto const filter = owner.m_filter_timing;
    auto const seed = owner.m_seed_time_us;
    auto const latest = owner.m_latest_time_us;
    auto const fusion = owner.m_fusion_time_us;
    auto const advanced = owner.m_advanced_at_us;
    auto const barometer_push = owner.m_barometer_push_time_us;
    auto const average = owner.m_average_period_us;
#else
    auto const configuration = owner.m_configuration;
    auto const configured = owner.m_configured;
    auto expected = configuration;
    // Admission and sizing are independently checked producer obligations.
    // Here the real helpers establish the expected caller result and delivery;
    // neither is replaced by a summary or assumed to succeed.
    bool const eligible =
        owner.m_seed_time_us == 0 && owner.valid_timing() &&
        formal_eskf::runtime::configure_timing(request, owner.m_filter_timing, Layout::imu_capacity, expected);

#endif
    bool const accepted = owner.configure(request, Layout::imu_capacity);
#if !FORMAL_ESKF_PROOF_OBSERVATION_FRAME
    __ESBMC_assert(accepted == eligible,
                   "Observation configure admits exactly the unseeded timing and capacity domain");
    if (accepted)
    {
        __ESBMC_assert(owner.m_configured && timing_proof::same(owner.m_configuration, expected),
                       "Observation configure publishes the complete derived configuration");
    }
    else
    {
        __ESBMC_assert(owner.m_configured == configured && timing_proof::same(owner.m_configuration, configuration),
                       "Rejected observation configure preserves the previous configuration and flag");
    }

#else
    __ESBMC_assert(construction_proof::same_observation_timing(owner.m_timing, timing) &&
                       imu_proof::same_timing(owner.m_filter_timing, filter) &&
                       same_timeline(owner.m_gnss_time, gnss_time) &&
                       same_timeline(owner.m_magnetic_time, magnetic_time) &&
                       same_timeline(owner.m_barometer_time, barometer_time) && owner.m_seed_time_us == seed &&
                       owner.m_latest_time_us == latest && owner.m_fusion_time_us == fusion &&
                       owner.m_advanced_at_us == advanced && owner.m_barometer_push_time_us == barometer_push &&
                       same(owner.m_average_period_us, average),
                   "Observation configure retains all profiles, timelines, epochs and averaging state");
    __ESBMC_assert(gnss_metadata.unchanged(owner.m_gnss) && magnetic_metadata.unchanged(owner.m_magnetic) &&
                       barometer_metadata.unchanged(owner.m_barometer) && context_metadata.unchanged(owner.m_context),
                   "Observation configure retains every ring cursor and active length");
    // Compare every physical cell, including inactive slots. Fixed loops avoid
    // an unnecessary symbolic-index multiplexer over the whole payload array.
    for (unsigned slot = 0; slot < Layout::gnss_capacity; ++slot)
    {
        __ESBMC_assert(same_gnss(owner.m_gnss.m_samples[slot], gnss[slot]),
                       "Observation configure retains every typed field of all GNSS slots");
    }
    for (unsigned slot = 0; slot < Layout::magnetic_capacity; ++slot)
    {
        auto const & a = owner.m_magnetic.m_samples[slot];
        auto const & b = magnetic[slot];
        __ESBMC_assert(same_stamp(a, b) && geographic_frame_proof::same_matrix(a.sample.field_b, b.sample.field_b),
                       "Observation configure retains every typed field of all magnetic slots");
    }
    for (unsigned slot = 0; slot < Layout::barometer_capacity; ++slot)
    {
        auto const & a = owner.m_barometer.m_samples[slot];
        auto const & b = barometer[slot];
        __ESBMC_assert(same_stamp(a, b) && same(a.sample.altitude_m, b.sample.altitude_m),
                       "Observation configure retains every typed field of all barometer slots");
    }
    for (unsigned slot = 0; slot < Layout::context_capacity; ++slot)
    {
        __ESBMC_assert(same_context(owner.m_context.m_samples[slot], context[slot]),
                       "Observation configure retains every typed field of all context slots");
    }
#endif
    return accepted;
}
} // namespace observation_configuration_proof

void verify_session_observation_configuration(session_proof::Observations owner,
                                              formal_eskf::runtime::TimingParameters request)
{
    observation_configuration_proof::check_configuration(owner, request);
}
