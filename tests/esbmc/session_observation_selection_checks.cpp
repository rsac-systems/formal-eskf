// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/observation_selection.cpp"
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible observation selection witness"); }

float nondet_float() { std::abort(); }

namespace
{
using session_proof::Observations;

template <typename Record> void fill_record(Record & record, unsigned slot)
{
    record.time_us = 500 + 7 * slot;
    record.arrival_time_us = 1000 + slot;
    record.residual_delay_us = slot + 1;
    record.half_period_us = slot + 3;
    record.generation = slot + 5;
    record.sample.stamp = {400 + slot, {slot + 11, std::uint8_t(slot + 13), std::uint8_t(slot + 17)}};
}

void fill_record(Observations::GnssObservation & record, unsigned slot)
{
    fill_record<Observations::GnssObservation>(record, slot);
    record.sample.latitude_deg = -0.;
    record.sample.longitude_deg = std::numeric_limits<double>::quiet_NaN();
    record.sample.altitude_msl_m = slot + 19;
    record.sample.altitude_ellipsoid_m = slot + 23;
    record.sample.velocity_n(0) = slot + 29;
    record.sample.velocity_n(1) = -0.;
    record.sample.velocity_n(2) = std::numeric_limits<double>::infinity();
    record.sample.horizontal_accuracy_m = slot + 31;
    record.sample.vertical_accuracy_m = slot + 37;
    record.sample.speed_accuracy_m_s = slot + 41;
    record.sample.hdop = slot + 43;
    record.sample.vdop = slot + 47;
    record.sample.fix_type = 3;
    record.sample.satellites = std::uint8_t(slot + 7);
    record.sample.velocity_valid = slot % 2;
    record.sample.spoofed = slot % 3;
}

void fill_record(Observations::MagneticObservation & record, unsigned slot)
{
    fill_record<Observations::MagneticObservation>(record, slot);
    record.sample.field_b(0) = -0.;
    record.sample.field_b(1) = std::numeric_limits<double>::quiet_NaN();
    record.sample.field_b(2) = slot + 7;
}

void fill_record(Observations::BarometerObservation & record, unsigned slot)
{
    fill_record<Observations::BarometerObservation>(record, slot);
    record.sample.altitude_m = slot % 2 ? -0. : std::numeric_limits<double>::quiet_NaN();
}
} // namespace

int main()
{
    using namespace selection_proof;
    for (unsigned mode = 0; mode < 3; ++mode)
    {
        for (auto count : {std::size_t{0}, capacity - 1, capacity})
        {
            for (unsigned kind = 0; kind < 6; ++kind)
            {
                for (unsigned slot = 0; slot < 128; ++slot)
                {
                    Observations owner{formal_eskf::runtime::ObservationTiming{}};
                    for (unsigned i = 0; i < Layout::gnss_capacity; ++i)
                    {
                        fill_record(owner.m_gnss.m_samples[i], i);
                    }
                    for (unsigned i = 0; i < Layout::magnetic_capacity; ++i)
                    {
                        fill_record(owner.m_magnetic.m_samples[i], i);
                    }
                    for (unsigned i = 0; i < Layout::barometer_capacity; ++i)
                    {
                        fill_record(owner.m_barometer.m_samples[i], i);
                    }
                    auto & ring = owner.SELECTED_RING;
                    ring.m_length = capacity;
                    ring.m_count = kind == 0 ? 0 : count;
                    ring.m_oldest = capacity - 1;
                    ring.m_write = (ring.m_oldest + ring.m_count) % capacity;
                    owner.m_fusion_time_us = kind == 1 ? 499 : kind == 3 ? 500 : kind == 5 ? UINT64_MAX : 510;
                    owner.m_advanced_at_us = mode == 0 ? 0 : 700;
                    owner.SELECTED_TIME.selection_time_us = mode == 1 ? owner.m_fusion_time_us : 1;
                    owner.m_timing.maximum_age_us = kind == 3 ? 0 : kind == 4 ? 3 : UINT32_MAX;
                    Selected output;
                    fill_record(output, 199);
                    check_selection(owner, output, slot);
                    // A second selection in the same begun step must not
                    // consume another record or replay the previous result.
                    check_selection(owner, output, slot);
                }
            }
        }
    }
}
