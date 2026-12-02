// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/context_selection.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible context selection witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace selection_proof;
    for (unsigned mode = 0; mode < 8; ++mode)
    {
        for (unsigned slot = 0; slot < 128; ++slot)
        {
            Observations owner{formal_eskf::runtime::ObservationTiming{}};
            auto & ring = owner.m_context;
            ring.m_length = 128;
            ring.m_count = mode == 0 ? 1 : mode == 1 ? 127 : mode == 2 ? 0 : 128;
            ring.m_oldest = ring.m_length - 1;
            ring.m_write = (ring.m_oldest + ring.m_count) % ring.m_length;
            for (unsigned i = 0; i < 128; ++i)
            {
                auto & record = ring.m_samples[i];
                record.time_us = 100 + 7 * i;
                record.land_time_us = 95 + 7 * i;
                record.vehicle_time_us = 90 + 7 * i;
                record.land_known = mode != 6;
                record.landed = i % 2;
                record.at_rest = i % 3;
                record.in_ground_effect = i % 5;
                record.vehicle_known = mode != 7;
                record.armed = i % 7;
                record.fixed_wing = i % 11;
            }
            owner.m_seed_time_us = mode == 3 ? 0 : 50;
            owner.m_fusion_time_us = 2000;
            owner.m_timing.imu.maximum_interval_us = 10;
            for (auto time : {std::uint64_t{49}, std::uint64_t{100}, std::uint64_t{105}, std::uint64_t{110},
                              std::uint64_t{119}, std::uint64_t{992}, std::uint64_t{2000}, UINT64_MAX})
            {
                check_context(owner, time, mode == 4 ? 0 : mode == 5 ? 10 : 100, slot);
            }
        }
    }
}
