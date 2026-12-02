// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "parameter_frame.hpp"

namespace observation_configuration_proof
{
using geographic_frame_proof::same;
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

} // namespace observation_configuration_proof
