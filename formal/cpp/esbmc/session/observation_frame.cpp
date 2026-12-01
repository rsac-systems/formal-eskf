// SPDX-License-Identifier: BSD-3-Clause

#include "observation_seed.cpp"

namespace
{
template <typename Observation> bool same_stamp(Observation const & a, Observation const & b)
{
    return a.time_us == b.time_us && a.arrival_time_us == b.arrival_time_us &&
           a.residual_delay_us == b.residual_delay_us && a.half_period_us == b.half_period_us &&
           a.generation == b.generation && same_source_stamp(a.sample.stamp, b.sample.stamp);
}

bool same_gnss(Observations::GnssObservation const & a, Observations::GnssObservation const & b)
{
    auto const & x = a.sample;
    auto const & y = b.sample;
    bool equal = same_stamp(a, b) && same(x.latitude_deg, y.latitude_deg) && same(x.longitude_deg, y.longitude_deg) &&
                 same(x.altitude_msl_m, y.altitude_msl_m) && same(x.altitude_ellipsoid_m, y.altitude_ellipsoid_m) &&
                 same(x.horizontal_accuracy_m, y.horizontal_accuracy_m) &&
                 same(x.vertical_accuracy_m, y.vertical_accuracy_m) &&
                 same(x.speed_accuracy_m_s, y.speed_accuracy_m_s) && same(x.hdop, y.hdop) && same(x.vdop, y.vdop) &&
                 x.fix_type == y.fix_type && x.satellites == y.satellites && x.velocity_valid == y.velocity_valid &&
                 x.spoofed == y.spoofed;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal = equal && same(x.velocity_n(axis), y.velocity_n(axis));
    }
    return equal;
}

template <typename Ring> void save_metadata(Ring const & ring, std::size_t (&saved)[4])
{
    saved[0] = ring.m_length;
    saved[1] = ring.m_count;
    saved[2] = ring.m_oldest;
    saved[3] = ring.m_write;
}

template <typename Ring> void check_metadata(Ring const & ring, std::size_t const (&saved)[4])
{
    __ESBMC_assert(ring.m_length == saved[0] && ring.m_count == saved[1] && ring.m_oldest == saved[2] &&
                       ring.m_write == saved[3],
                   "Observation seed preserves every unrelated sensor-history cursor");
}
} // namespace

void check_session_observation_seed_frame(Observations & owner, Observations::Seed initial)
{
    Observations::GnssObservation gnss[Layout::gnss_capacity];
    Observations::MagneticObservation magnetic[Layout::magnetic_capacity];
    Observations::BarometerObservation barometer[Layout::barometer_capacity];
    std::uint64_t context_clocks[Layout::context_capacity][3];
    bool context_flags[Layout::context_capacity][7];
    std::size_t gnss_meta[4], mag_meta[4], baro_meta[4];
    save_metadata(owner.m_gnss, gnss_meta);
    save_metadata(owner.m_magnetic, mag_meta);
    save_metadata(owner.m_barometer, baro_meta);
    auto const timing = owner.m_timing;
    auto const filter = owner.m_filter_timing;
    auto const configuration = owner.m_configuration;
    auto const configured = owner.m_configured;
    for (unsigned i = 0; i < Layout::gnss_capacity; ++i)
    {
        gnss[i] = owner.m_gnss.m_samples[i];
    }
    for (unsigned i = 0; i < Layout::magnetic_capacity; ++i)
    {
        magnetic[i] = owner.m_magnetic.m_samples[i];
    }
    for (unsigned i = 0; i < Layout::barometer_capacity; ++i)
    {
        barometer[i] = owner.m_barometer.m_samples[i];
    }
    for (unsigned i = 1; i < Layout::context_capacity; ++i)
    {
        auto const & cell = owner.m_context.m_samples[i];
        context_clocks[i][0] = cell.time_us;
        context_clocks[i][1] = cell.land_time_us;
        context_clocks[i][2] = cell.vehicle_time_us;
        context_flags[i][0] = cell.land_known;
        context_flags[i][1] = cell.landed;
        context_flags[i][2] = cell.at_rest;
        context_flags[i][3] = cell.in_ground_effect;
        context_flags[i][4] = cell.vehicle_known;
        context_flags[i][5] = cell.armed;
        context_flags[i][6] = cell.fixed_wing;
    }

    check_session_observation_seed(owner, initial);

    check_metadata(owner.m_gnss, gnss_meta);
    check_metadata(owner.m_magnetic, mag_meta);
    check_metadata(owner.m_barometer, baro_meta);
    __ESBMC_assert(owner.m_context.m_length == Layout::context_capacity && owner.m_context.m_oldest == 0 &&
                       owner.m_context.m_count == pushes && owner.m_context.m_write == pushes,
                   "Observation seed changes context metadata only through the qualified first push");
    for (unsigned i = 1; i < Layout::context_capacity; ++i)
    {
        auto const & cell = owner.m_context.m_samples[i];
        __ESBMC_assert(cell.time_us == context_clocks[i][0] && cell.land_time_us == context_clocks[i][1] &&
                           cell.vehicle_time_us == context_clocks[i][2] && cell.land_known == context_flags[i][0] &&
                           cell.landed == context_flags[i][1] && cell.at_rest == context_flags[i][2] &&
                           cell.in_ground_effect == context_flags[i][3] && cell.vehicle_known == context_flags[i][4] &&
                           cell.armed == context_flags[i][5] && cell.fixed_wing == context_flags[i][6],
                       "Observation caller preserves every other physical context slot");
    }
    auto const & after = owner.m_timing;
    __ESBMC_assert(
        imu_proof::same_timing(after.imu, timing.imu) && imu_proof::same_timing(owner.m_filter_timing, filter) &&
            imu_proof::same_configuration(owner.m_configuration, configuration) && owner.m_configured == configured &&
            after.maximum_age_us == timing.maximum_age_us && after.gnss_spacing_us == timing.gnss_spacing_us &&
            after.magnetic_spacing_us == timing.magnetic_spacing_us &&
            after.barometer_spacing_us == timing.barometer_spacing_us &&
            same(after.interval_history_weight, timing.interval_history_weight) &&
            same(after.interval_sample_weight, timing.interval_sample_weight),
        "Observation seed preserves every timing and accepted-configuration field");
    for (unsigned i = 0; i < Layout::gnss_capacity; ++i)
    {
        __ESBMC_assert(same_gnss(owner.m_gnss.m_samples[i], gnss[i]),
                       "Observation seed preserves every field of all GNSS physical slots");
    }
    for (unsigned i = 0; i < Layout::magnetic_capacity; ++i)
    {
        auto const & a = owner.m_magnetic.m_samples[i];
        auto const & b = magnetic[i];
        __ESBMC_assert(same_stamp(a, b), "Observation seed preserves every magnetic clock and identity");
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            __ESBMC_assert(same(a.sample.field_b(axis), b.sample.field_b(axis)),
                           "Observation seed preserves every magnetic field coefficient");
        }
    }
    for (unsigned i = 0; i < Layout::barometer_capacity; ++i)
    {
        auto const & a = owner.m_barometer.m_samples[i];
        auto const & b = barometer[i];
        __ESBMC_assert(same_stamp(a, b) && same(a.sample.altitude_m, b.sample.altitude_m),
                       "Observation seed preserves every field of all barometer physical slots");
    }
}

void verify_session_observation_seed_frame(Observations owner, Observations::Seed initial)
{
    check_session_observation_seed_frame(owner, initial);
}
