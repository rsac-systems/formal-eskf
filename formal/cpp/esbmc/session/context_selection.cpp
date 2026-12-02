// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"

namespace selection_proof
{
void check_context(Observations & owner, std::uint64_t time, std::uint64_t maximum_age, unsigned slot)
{
    __ESBMC_assume(slot < 128);
    auto & ring = owner.m_context;
    assume_ring<Layout::context_capacity>(ring);

    ObservationFrame const before(owner, slot);
    Context expected{};
    if (owner.m_seed_time_us != 0 && time >= owner.m_seed_time_us && time <= owner.m_fusion_time_us)
    {
        std::size_t last = 0;
        for (std::size_t ordinal = 0; ordinal < ring.m_count; ++ordinal)
        {
            auto const index = (ring.m_oldest + ordinal) % ring.m_length;
            if (ring.m_samples[index].time_us <= time)
            {
                last = ordinal + 1;
            }
        }
        if (last != 0)
        {
            auto const & record = ring.m_samples[(ring.m_oldest + last - 1) % ring.m_length];
            if (time - record.time_us < owner.m_timing.imu.maximum_interval_us)
            {
                expected.time_us = record.time_us;
                expected.land = {record.land_time_us, record.land_known && time - record.land_time_us < maximum_age,
                                 record.landed, record.at_rest, record.in_ground_effect};
                expected.vehicle = {record.vehicle_time_us,
                                    record.vehicle_known && time - record.vehicle_time_us < maximum_age, record.armed,
                                    record.fixed_wing};
            }
        }
    }

    auto const actual = owner.context(time, maximum_age);
    __ESBMC_assert(session_proof::same_context(actual, expected),
                   "Context selects the latest eligible IMU record with separate land and vehicle freshness");
    before.check(owner);
}
} // namespace selection_proof
