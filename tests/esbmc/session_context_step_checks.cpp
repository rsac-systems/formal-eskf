// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_CONTEXT_SLOT
#include "../../formal/cpp/esbmc/session/context_slot.cpp"
#else
#include "../../formal/cpp/esbmc/session/context_steps.cpp"
#endif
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible context-step witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace selection_proof;
    for (unsigned watched = 0; watched < 128; ++watched)
    {
        Observations history{formal_eskf::runtime::ObservationTiming{}};
        auto & ring = history.m_context;
        ring.m_count = 128;
        history.m_timing.imu.maximum_interval_us = 10;
        for (unsigned i = 0; i < 128; ++i)
        {
            auto & record = ring.m_samples[i];
            record.time_us = 100 + i;
            record.land_time_us = 97 + i;
            record.vehicle_time_us = 94 + i;
            record.land_known = i % 2;
            record.vehicle_known = i % 3;
            record.landed = i % 5;
            record.at_rest = i % 7;
            record.in_ground_effect = i % 11;
            record.armed = i % 13;
            record.fixed_wing = i % 17;
        }
        for (std::size_t cursor = 0; cursor < 128; ++cursor)
        {
#if FORMAL_ESKF_PROOF_CONTEXT_SLOT
            check_context_slot(ring, cursor, watched);
#else
            auto const time = ring.m_samples[cursor == 0 ? 127 : cursor - 1].time_us;
            for (auto query : {time - 1, time, time + 10, UINT64_MAX})
            {
                for (auto age : {std::uint64_t{0}, std::uint64_t{5}, UINT64_MAX})
                {
                    Context output{71, {73, true, false, true, false}, {79, false, true, false}};
                    auto const & record = ring.m_samples[cursor == 0 ? 127 : cursor - 1];
                    check_context_step(history, cursor, query, age, output, watched, record);
                }
            }
#endif
        }
#if !FORMAL_ESKF_PROOF_CONTEXT_SLOT
        // A partial ring distinguishes oldest from the initial search cursor.
        ring.m_count = ring.m_write = 17;
        Context output{};
        check_context_step(history, 17, 116, 10, output, watched, ring.m_samples[16]);
        ring.m_count = 0;
        ring.m_write = ring.m_oldest;
        check_context_empty(history, UINT64_MAX, UINT64_MAX, watched);
#endif
    }
}
